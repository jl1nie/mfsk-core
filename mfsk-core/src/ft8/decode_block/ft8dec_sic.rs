// SPDX-License-Identifier: GPL-3.0-only
//! `ft8dec`'s streaming subtraction, for the cells flow: the audio **minus every signal decoded so far**, served as a
//! [`PcmSource`] that the byte demux reads forward, so no copy of the slot is made, only a ring of one and a half symbols
//! beyond a frame.
//!
//! **A deliberate divergence from WSJT-X** (`subtractft8.f90`: an FFT-based low-pass of the correlation of the whole slot with each
//! signal's reference). Ported from `ft8dec.c` (icap-sdk 1ca9f04, MIT), as the file names its lines in the comments below: each
//! decoded signal's GFSK reference (BT 2, the `gstep` transition of 24/128 of a symbol each side of a boundary) is correlated, symbol
//! by symbol, with the **input** chunk (`sig_corr`, 243-279), and subtracted, with a complex amplitude **linearly interpolated between
//! symbol centres**, from the **output** chunk 1.5 symbols behind (`sig_sub`, 280-319); `build_wf` (321-379) is the loop that
//! drives them, here [`ResidualSource::read`]. After the whole slot has been read, the frequency of each signal is corrected from the
//! phase steps between its symbols (`build_wf` 373-377: [`ResidualSource::finish`]).
//!
//! Why: the exact subtraction the library has (`subtract_tones_lpf`) costs about 18 M instructions a signal on the host (two full-length
//! FFTs); this one has no FFT: a few operations a sample over the signal's own span
//! (`docs/notes/FT8_WINDOW_AND_COARSE_DESIGN.md`, 22-23).

use alloc::vec;
use alloc::vec::Vec;

#[cfg(not(feature = "std"))]
#[allow(unused_imports)]
// needed with no std in the graph; a dep linking std (the dev-only rustfft) makes f32's own methods shadow it
use num_traits::Float;

use super::super::decode::{DecodeDepth, DecodeResult};
use super::super::params::NN;
use super::cells_flow::{CellTables, CellsWorker, Found, RETRY_MIN_SHIFT, View};
use super::coarse_lib::{HalfDbCells, coarse_sync_gated_cells, search_near_into};
use super::coarse_sync::GatedSearch;
use super::process_candidates::Ft8BpScratch;
use super::spectrogram::cell_spectrogram_gain;
use super::types::{AudioSample, Ft8Rate, SAMPLE_RATE_HZ};
use crate::engine::scalar::Cmplx;
use crate::engine::source::{PcmSource, SliceSource};
use crate::engine::sync::SyncCandidate;
use crate::engine::tx::message_to_tones;

/// Tone spacing, Hz (`ft8dec`'s `df`: fs / block).
const TONE_HZ: f32 = 6.25;
/// GFSK transition zone, 1/128 symbol each side of a symbol boundary (`ft8dec.c` 217: `1 - gstep[24]` = 0.002).
const GZ: usize = 24;
/// Entries of the reference oscillator's sine table (`ft8dec.c` 108: linear interpolation, error < 2e-5).
const STAB: usize = 512;

/// GFSK (BT = 2) frequency step `S(d) = (1 + erf(pi sqrt(2 / ln 2) 2 d)) / 2`, `d = j / 128` symbol from the boundary (`ft8dec.c` 89-93).
// the table is `ft8dec.c`'s, digit for digit (7 digits: more than an `f32` keeps)
#[allow(clippy::excessive_precision)]
const GSTEP: [f32; 33] = [
    0.5000000, 0.5469344, 0.5932215, 0.6382405, 0.6814223, 0.7222704, 0.7603782, 0.7954389,
    0.8272514, 0.8557185, 0.8808406, 0.9027049, 0.9214715, 0.9373570, 0.9506183, 0.9615363,
    0.9704009, 0.9774992, 0.9831046, 0.9874701, 0.9908230, 0.9933627, 0.9952600, 0.9966577,
    0.9976732, 0.9984008, 0.9989150, 0.9992733, 0.9995196, 0.9996865, 0.9997981, 0.9998717,
    0.9999195,
];

/// A decoded signal to subtract (`ft8dec.c`'s `sig_t`, 95-100): the frequency of tone 0, the sample at which symbol 0 starts (may be before the
/// slot) and the 79 tones.
#[derive(Clone, Debug)]
pub(super) struct SubSig {
    pub(super) f0: f32,
    pub(super) t0: i64,
    pub(super) tones: [u8; NN],
}

/// Per signal while streaming (`sst_t`, 102-107): opaque, only `Default` and `Clone`; a [`SicScratch`] over the caller's own slices needs a slice of them
/// ([`sic_signal_capacity`] of them).
#[derive(Clone, Copy, Default)]
pub struct SigState {
    /// Reference phase at the correlation / subtraction sample (2^32 = one turn).
    phc: u32,
    phs: u32,
    /// Symbol correlations, ring by symbol index & 3.
    cr: [f32; 4],
    ci: [f32; 4],
    /// `sum c[k] conj(c[k - 1])`: the frequency correction.
    pr: f32,
    pi: f32,
    started_c: bool,
    started_s: bool,
}

/// What the signals share: the sine table and the sample-in-symbol to 1/128-symbol map.
struct Tabs<'a> {
    sn: [f32; STAB + STAB / 4 + 1],
    gidx: &'a mut [u8],
    block: usize,
    fscale: f32,
    /// The samples of a symbol (`wi`) before `flat_lo` and from `flat_hi` are in the GFSK transition zones (`d < GZ` or `d >= 128 - GZ`: the phase from the table), the ones between are flat (the
    /// phasor rotates): `gidx` is non-decreasing, so the two zones are one run each. Found once from `gidx`, so the runs are the per-sample test's, sample for sample.
    flat_lo: usize,
    flat_hi: usize,
}

impl<'a> Tabs<'a> {
    fn new(fs: usize, block: usize, gidx: &'a mut [u8]) -> Self {
        let mut sn = [0.0f32; STAB + STAB / 4 + 1];
        for (i, v) in sn.iter_mut().enumerate() {
            *v = (core::f64::consts::TAU * i as f64 / STAB as f64).sin() as f32;
        }
        for (i, g) in gidx[..block].iter_mut().enumerate() {
            *g = (i * 128 / block) as u8;
        }
        let flat_lo = gidx[..block]
            .iter()
            .position(|&d| d as usize >= GZ)
            .unwrap_or(block);
        let flat_hi = gidx[..block]
            .iter()
            .position(|&d| d as usize >= 128 - GZ)
            .unwrap_or(block);
        Self {
            sn,
            gidx,
            block,
            fscale: 4294967296.0 / fs as f32,
            flat_lo,
            flat_hi,
        }
    }

    /// cos / sin of a 32-bit phase: the table with linear interpolation (`psc`, 149-157).
    #[inline]
    fn psc(&self, ph: u32) -> (f32, f32) {
        let j = (ph >> 23) as usize;
        let fr = (ph & 0x7F_FFFF) as f32 * (1.0 / 8388608.0);
        let t = &self.sn[j..];
        let si = t[0] + (t[1] - t[0]) * fr;
        let co = t[STAB / 4] + (t[STAB / 4 + 1] - t[STAB / 4]) * fr;
        (co, si)
    }

    /// Phase increment per sample (2^32 / fs units) of symbol `k` at 1/128-symbol position `d` (`ph_inc`, 218-224).
    #[inline]
    fn ph_inc(&self, s: &SubSig, k: usize, d: usize) -> u32 {
        let mut t = s.tones[k] as f32;
        if d < GZ {
            let p = if k > 0 { s.tones[k - 1] } else { s.tones[0] } as f32;
            t += (p - t) * (1.0 - GSTEP[d]);
        } else if d >= 128 - GZ {
            let nx = if k < NN - 1 {
                s.tones[k + 1]
            } else {
                s.tones[NN - 1]
            } as f32;
            t += (nx - t) * (1.0 - GSTEP[128 - d]);
        }
        ((s.f0 + TONE_HZ * t) * self.fscale) as i32 as u32
    }

    /// The reference phase at sample `u` of the signal (phase 0 at `u = 0`; `ph_at`, 226-236).
    fn ph_at(&self, s: &SubSig, u: i64) -> u32 {
        let mut ph = 0u32;
        let end = u.min((NN * self.block) as i64);
        for v in 0..end.max(0) as usize {
            let ks = v / self.block;
            let d = self.gidx[v - ks * self.block] as usize;
            ph = ph.wrapping_add(self.ph_inc(s, ks, d));
        }
        ph
    }

    /// Correlate the **input** chunk `x` (samples `a .. a + x.len()` of the stream) with the signal's reference (`sig_corr`, 243-279).
    ///
    /// The samples of a symbol come in runs of one kind (transition zone, flat, transition zone), so the loop runs over a run at a time with the symbol's two
    /// correlations in registers; the arithmetic and its order are the per-sample loop's (bit for bit the same cells: `examples/sic_probe.rs`, 60 slots).
    fn sig_corr(&self, s: &SubSig, t: &mut SigState, a: i64, x: &[f32]) {
        let block = self.block;
        let n = x.len();
        let mut u = a - s.t0;
        let mut j = 0usize;
        if u < 0 {
            j = (-u) as usize;
            u = 0;
        }
        if u >= (NN * block) as i64 || j >= n {
            return;
        }
        let u = u as usize;
        let (mut ks, mut wi) = (u / block, u % block);
        if !t.started_c {
            t.started_c = true;
            t.phc = self.ph_at(s, u as i64);
        }
        let mut flat = self.ph_inc(s, ks, 64);
        let mut ph = t.phc;
        let (mut co, mut si) = (0.0f32, 0.0f32);
        let (mut fc, mut fsn) = self.psc(flat);
        let mut rot = false; // in the flat part: rotate instead of table lookups
        while j < n {
            if wi == 0 {
                let q = ks & 3;
                t.cr[q] = 0.0;
                t.ci[q] = 0.0;
                flat = self.ph_inc(s, ks, 64);
                (fc, fsn) = self.psc(flat);
            }
            let q = ks & 3;
            let (mut cr, mut ci) = (t.cr[q], t.ci[q]);
            let (tz, end) = if wi < self.flat_lo {
                (true, self.flat_lo)
            } else if wi < self.flat_hi {
                (false, self.flat_hi)
            } else {
                (true, block)
            };
            let run = (end - wi).min(n - j);
            let xs = &x[j..j + run];
            if tz {
                let gs = &self.gidx[wi..wi + run];
                for (&xv, &d) in xs.iter().zip(gs) {
                    let (co, si) = self.psc(ph);
                    cr += xv * co;
                    ci -= xv * si;
                    ph = ph.wrapping_add(self.ph_inc(s, ks, d as usize));
                }
                rot = false;
            } else {
                for &xv in xs {
                    if !rot {
                        (co, si) = self.psc(ph);
                        rot = true;
                    } else {
                        let t2 = co * fc - si * fsn;
                        si = si * fc + co * fsn;
                        co = t2;
                    }
                    cr += xv * co;
                    ci -= xv * si;
                    ph = ph.wrapping_add(flat);
                }
            }
            t.cr[q] = cr;
            t.ci[q] = ci;
            wi += run;
            j += run;
            if wi == block {
                if ks > 0 {
                    // symbol `ks` complete: its phase step against `ks - 1`
                    let (qa, qb) = (ks & 3, (ks - 1) & 3);
                    t.pr += t.cr[qa] * t.cr[qb] + t.ci[qa] * t.ci[qb];
                    t.pi += t.ci[qa] * t.cr[qb] - t.cr[qa] * t.ci[qb];
                }
                wi = 0;
                ks += 1;
                if ks == NN {
                    break;
                }
            }
        }
        t.phc = ph;
    }

    /// Subtract the signal from the **output** chunk (samples `a .. a + n` of the stream, in the ring at `idx & mask`), with the complex
    /// amplitude linearly interpolated between symbol centres (`sig_sub`, 280-319). Runs as [`sig_corr`](Self::sig_corr) does: the zone boundaries and the
    /// symbol's middle (where the amplitude ramp restarts) end a run.
    fn sig_sub(
        &self,
        s: &SubSig,
        t: &mut SigState,
        a: i64,
        ring: &mut [f32],
        mask: usize,
        n: usize,
    ) {
        let block = self.block;
        let half = block / 2;
        let ab = 2.0 / block as f32;
        let inv = 1.0 / block as f32;
        let mut u = a - s.t0;
        let mut j = 0usize;
        if u < 0 {
            j = (-u) as usize;
            u = 0;
        }
        if u >= (NN * block) as i64 || j >= n {
            return;
        }
        let u = u as usize;
        let (mut ks, mut wi) = (u / block, u % block);
        let mut ri = (a as usize).wrapping_add(j) & mask;
        if !t.started_s {
            t.started_s = true;
            t.phs = self.ph_at(s, u as i64);
        }
        let mut flat = self.ph_inc(s, ks, 64);
        let mut ph = t.phs;
        let (mut co, mut si) = (0.0f32, 0.0f32);
        let (mut fc, mut fsn) = self.psc(flat);
        let mut rot = false;
        let (mut ar, mut ai, mut dar, mut dai) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
        let mut seg = true; // (re)start the amplitude ramp
        while j < n {
            if wi == 0 {
                flat = self.ph_inc(s, ks, 64);
                (fc, fsn) = self.psc(flat);
            }
            if seg || wi == 0 || wi == half {
                // amplitude: linear between symbol centres
                let (k0, k1, w);
                if wi < half {
                    k0 = if ks > 0 { ks - 1 } else { 0 };
                    k1 = ks;
                    w = if ks > 0 {
                        (wi + half) as f32 * inv
                    } else {
                        1.0
                    };
                } else {
                    k0 = ks;
                    k1 = if ks < NN - 1 { ks + 1 } else { ks };
                    w = if ks < NN - 1 {
                        (wi - half) as f32 * inv
                    } else {
                        0.0
                    };
                }
                let dr = t.cr[k1 & 3] - t.cr[k0 & 3];
                let di = t.ci[k1 & 3] - t.ci[k0 & 3];
                ar = ab * (t.cr[k0 & 3] + dr * w);
                ai = ab * (t.ci[k0 & 3] + di * w);
                let edge = (wi < half && ks == 0) || (wi >= half && ks == NN - 1);
                dar = if edge { 0.0 } else { ab * dr * inv };
                dai = if edge { 0.0 } else { ab * di * inv };
                seg = false;
            }
            // the run: to the next boundary (a zone's end, the symbol's middle, the symbol's end) or the chunk's end
            let (tz, mut end) = if wi < self.flat_lo {
                (true, self.flat_lo)
            } else if wi < self.flat_hi {
                (false, self.flat_hi)
            } else {
                (true, block)
            };
            if wi < half && half < end {
                end = half;
            }
            let run = (end - wi).min(n - j);
            if tz {
                for r in 0..run {
                    (co, si) = self.psc(ph);
                    ring[ri] -= ar * co - ai * si;
                    ar += dar;
                    ai += dai;
                    ri = (ri + 1) & mask;
                    ph = ph.wrapping_add(self.ph_inc(s, ks, self.gidx[wi + r] as usize));
                }
                rot = false;
            } else {
                for _ in 0..run {
                    if !rot {
                        (co, si) = self.psc(ph);
                        rot = true;
                    } else {
                        let t2 = co * fc - si * fsn;
                        si = si * fc + co * fsn;
                        co = t2;
                    }
                    ring[ri] -= ar * co - ai * si;
                    ar += dar;
                    ai += dai;
                    ri = (ri + 1) & mask;
                    ph = ph.wrapping_add(flat);
                }
            }
            wi += run;
            j += run;
            if wi == block {
                wi = 0;
                ks += 1;
                if ks == NN {
                    break;
                }
            }
        }
        t.phs = ph;
    }
}

/// The memory of the subtraction flow, **owned once** and lent to every pass of every slot ([`SicStorage::scratch`]): the ring (8 192 `f32`, 32 KB), the chunk
/// buffers (a half symbol: 640 samples at 8 kHz), the symbol-index table and the signals' correlation states. A firmware makes one at boot and keeps it; the
/// placement is the allocator's (the ring is 32 KB, so above the board's 2 KB internal-DRAM threshold: PSRAM unless the firmware routes it).
pub struct SicStorage {
    ring: Vec<f32>,
    rd: Vec<f32>,
    raw: Vec<i16>,
    gidx: Vec<u8>,
    st: Vec<SigState>,
}

/// [`SicStorage`] lent for one flow ([`sic_passes`]).
pub struct SicScratch<'a> {
    ring: &'a mut [f32],
    rd: &'a mut [f32],
    raw: &'a mut [i16],
    gidx: &'a mut [u8],
    st: &'a mut [SigState],
    /// [`SicScratch::whole_slot`]'s threshold: `None` streams (the board's way).
    whole: Option<f32>,
    /// [`SicScratch::later_cap`]: the candidates of a pass after the second, if fewer than the default's.
    later_cap: Option<usize>,
    /// [`SicScratch::gain_shift`]: the cells' gain, given instead of read from the source.
    gain: Option<u32>,
}

/// Signals a flow of `passes` passes with `max_cand` candidates decodes at most (`SicStorage` must hold that many): the first pass's candidates and each later
/// pass's cap.
pub const fn sic_signal_capacity(max_cand: usize, passes: usize) -> usize {
    let later = if (max_cand / PASS_CAND_DIV) > PASS_CAND_MIN {
        max_cand / PASS_CAND_DIV
    } else {
        PASS_CAND_MIN
    };
    let later = if later < max_cand { later } else { max_cand };
    max_cand + passes.saturating_sub(1) * later
}

impl<'a> SicScratch<'a> {
    /// A scratch over **the firmware's own memory** (a ring in internal DRAM, say): `ring` is exactly 8 192 samples, `rd` and `raw` at least a half symbol
    /// (`rate.nsps() / 2`), `gidx` at least a symbol (`rate.nsps()`), `st` at least [`sic_signal_capacity`] states. Their contents on entry do not matter.
    /// Panics if one is too small.
    pub fn new(
        rate: Ft8Rate,
        ring: &'a mut [f32],
        rd: &'a mut [f32],
        raw: &'a mut [i16],
        gidx: &'a mut [u8],
        st: &'a mut [SigState],
    ) -> Self {
        let (block, sub) = (rate.nsps(), rate.nsps() / 2);
        assert!(
            ring.len() == RING && rd.len() >= sub && raw.len() >= sub && gidx.len() >= block,
            "SicScratch::new: ring {} (need {RING}), rd {} and raw {} (need {sub}), gidx {} (need {block})",
            ring.len(),
            rd.len(),
            raw.len(),
            gidx.len()
        );
        Self {
            ring,
            rd,
            raw,
            gidx,
            st,
            whole: None,
            later_cap: None,
            gain: None,
        }
    }

    /// The subtraction **over the whole slot in memory** instead of streamed (a host's, a Pi's: one more copy of the slot, 240 KB at 8 kHz): each pass subtracts
    /// the signals **one at a time**, each fitted on what the ones before it left (`subtractft8.f90`'s order; the streamed one fits every signal on the input,
    /// so overlapping signals bias each other's amplitudes), and a decode at `refine_min_snr_db` or more (`None`: none) gets its frame start refined first from
    /// the slot's audio (the fitted power at the start and 2.5 ms either side, and the parabola's vertex). Measured on the 60 real slots (`docs/notes/FT8_REPLY_TIMELINE.md` section 8.8; `jt9`'s 1 458):
    /// `p0_window` with 2 passes 1 217 -> 1 242, with 4 passes 1 231 -> 1 264 (17 -> 19 decodes `jt9` lacks, each a QSO the neighbouring slots carry); on a Pi Zero 2 W in
    /// the stream (`pi3_stream sic=14.0 osd=inline`, one core) 1 253 -> 1 275, the SIC's backlog +48 ms at the median (419 -> 467 ms), the tail unchanged.
    pub fn whole_slot(mut self, refine_min_snr_db: Option<f32>) -> Self {
        self.whole = Some(refine_min_snr_db.unwrap_or(f32::INFINITY));
        self
    }

    /// A pass after the second (the third on) decodes at most `cap` candidates, if that is fewer than every later pass's (`max_cand / 2`, 8 at least): the
    /// third pass of a crowded slot finds what the first subtraction left near its new signals, and its OSD failures are the SIC's cost. **A further divergence
    /// from `ft8dec`**, which decodes `max_cand` candidates every pass (the default cap's is `PASS_CAND_DIV`'s). Measured on a Pi Zero 2 W in the stream
    /// (`pi3_stream`, one core, the 60 real slots, `whole_slot(Some(10.0))`; `docs/notes/FT8_REPLY_TIMELINE.md` section 8.9), found of `jt9`'s 1 458: the SIC at
    /// 14.0 s, 3 passes 1 281 with the third pass's cap 15 or 8, its worst case done at 14.97 s and 14.88 s (2 passes: 1 250, 14.70 s); at 13.6 s 1 284 with
    /// either cap, done at 14.50 s and 14.45 s.
    pub fn later_cap(mut self, cap: usize) -> Self {
        self.later_cap = Some(cap);
        self
    }

    /// The cells' gain shift of the later passes ([`gain_shift_for_peak`](super::gain_shift_for_peak) of the slot), given instead of read from the source's peak: for a
    /// source that is **not the slot's audio** but a part of it (a narrow band rebuilt round a QSO partner), whose own peak would put the rewritten cells on another
    /// scale than the store's first pass and its SNR baseline.
    pub fn gain_shift(mut self, shift: u32) -> Self {
        self.gain = Some(shift);
        self
    }
}

impl SicStorage {
    /// Storage for flows at `rate` over at most `max_signals` signals (`sic_signal_capacity`).
    pub fn new(rate: Ft8Rate, max_signals: usize) -> Self {
        let (block, sub) = (rate.nsps(), rate.nsps() / 2);
        Self {
            ring: vec![0.0; RING],
            rd: vec![0.0; sub],
            raw: vec![0i16; sub],
            gidx: vec![0u8; block],
            st: vec![SigState::default(); max_signals],
        }
    }

    /// The memory, lent.
    pub fn scratch(&mut self) -> SicScratch<'_> {
        SicScratch {
            ring: &mut self.ring,
            rd: &mut self.rd,
            raw: &mut self.raw,
            gidx: &mut self.gidx,
            st: &mut self.st,
            whole: None,
            later_cap: None,
            gain: None,
        }
    }
}

/// The audio minus the signals, read forward (`build_wf`'s streaming loop, 321-379). The input is pulled from `inner` in chunks of half a
/// symbol and correlated with every signal; the output chunk 1.5 symbols behind has each signal's reference subtracted and is final.
/// `read` serves only final samples; a read behind the ring (8192 samples) is an error. **Over the caller's memory**: the signals (corrected in place by
/// [`finish`](Self::finish)) and the [`SicScratch`] are borrowed, nothing is allocated.
pub(super) struct ResidualSource<'a, A: PcmSource> {
    inner: &'a mut A,
    sigs: &'a mut [SubSig],
    st: &'a mut [SigState],
    tabs: Tabs<'a>,
    sub: usize,
    lag: usize,
    fs: usize,
    ring: &'a mut [f32],
    mask: usize,
    /// Next input sample (all before it are in the ring and correlated) and next output sample (all before it are final).
    n: i64,
    m: i64,
    rd: &'a mut [f32],
    raw: &'a mut [i16],
}

/// Ring samples: a power of two above a demux read (3 072 samples: three blocks of the forward window) plus the lag, a half symbol of
/// chunk and the demux's reach back.
const RING: usize = 8192;

impl<'a, A: PcmSource> ResidualSource<'a, A> {
    pub(super) fn new(
        inner: &'a mut A,
        rate: Ft8Rate,
        sigs: &'a mut [SubSig],
        mem: &'a mut SicScratch<'_>,
    ) -> Self {
        let (fs, block) = (rate.hz() as usize, rate.nsps());
        let sub = block / 2;
        assert!(
            mem.ring.len() == RING
                && mem.rd.len() >= sub
                && mem.raw.len() >= sub
                && mem.gidx.len() >= block
                && mem.st.len() >= sigs.len(),
            "the SicScratch is too small for {} signals at {rate:?}",
            sigs.len()
        );
        // a fresh flow starts from what a fresh allocation was: a zero ring, default states
        mem.ring.fill(0.0);
        mem.st[..sigs.len()].fill(SigState::default());
        Self {
            inner,
            sigs,
            st: &mut mem.st[..],
            tabs: Tabs::new(fs, block, &mut mem.gidx[..]),
            sub,
            lag: 3 * sub,
            fs,
            ring: &mut mem.ring[..],
            mask: RING - 1,
            n: 0,
            m: 0,
            rd: &mut mem.rd[..sub],
            raw: &mut mem.raw[..sub],
        }
    }

    /// One step of `build_wf`: the next input chunk, read, put in the ring and correlated; and, once the lag has been primed, the output chunk
    /// that many samples behind, subtracted.
    fn step(&mut self) {
        let sub = self.sub;
        self.inner.read(self.n, self.raw);
        for (j, (&r, d)) in self.raw.iter().zip(self.rd.iter_mut()).enumerate() {
            *d = r as f32;
            self.ring[(self.n as usize + j) & self.mask] = r as f32;
        }
        for (s, t) in self.sigs.iter().zip(self.st.iter_mut()) {
            self.tabs.sig_corr(s, t, self.n, self.rd);
        }
        self.n += sub as i64;
        if self.n - self.m >= (self.lag + sub) as i64 {
            for (s, t) in self.sigs.iter().zip(self.st.iter_mut()) {
                self.tabs.sig_sub(s, t, self.m, self.ring, self.mask, sub);
            }
            self.m += sub as i64;
        }
    }

    /// Correct the signals in place from the symbol phase steps (`build_wf` 373-377): `f0 += (pi / pr) fs / (2 pi block)` when the steps
    /// agree (`pr > 0`, `|pi| < pr`). Call after the whole slot has been read.
    pub(super) fn finish(self) {
        let block = self.tabs.block as f32;
        for (s, t) in self.sigs.iter_mut().zip(self.st.iter()) {
            if t.pr > 0.0 && t.pi.abs() < t.pr {
                s.f0 += (t.pi / t.pr) * self.fs as f32 / (core::f32::consts::TAU * block);
            }
        }
    }
}

impl<A: PcmSource> PcmSource for ResidualSource<'_, A> {
    fn len(&self) -> usize {
        self.inner.len()
    }

    fn read(&mut self, start: i64, out: &mut [i16]) {
        let end = start + out.len() as i64;
        while self.m < end {
            self.step();
        }
        let oldest = self.n - RING as i64;
        let len = self.inner.len() as i64;
        for (i, o) in out.iter_mut().enumerate() {
            let idx = start + i as i64;
            *o = if idx < 0 || idx >= len {
                0
            } else {
                assert!(
                    idx >= oldest,
                    "read at {idx} behind the ring (from {oldest})"
                );
                self.ring[idx as usize & self.mask]
                    .round()
                    .clamp(i16::MIN as f32, i16::MAX as f32) as i16
            };
        }
    }
}

/// A pass after the first decodes at most `max_cand / PASS_CAND_DIV` candidates (at least `PASS_CAND_MIN`). **A deliberate divergence from `ft8dec`**, which decodes
/// `max_cand` (300) candidates every pass: next to a subtracted signal the candidates are mostly what is left of it, and each that fails costs an OSD (about
/// 10 M instructions). Measured (60 slots, 30 candidates, 2 passes): all 30 candidates of the pass 1 197 hits at 1 195 M instructions a slot, 15 of them
/// 1 192 at 876 M, 12 1 185 at 824 M, 10 1 175 at 791 M.
const PASS_CAND_DIV: usize = 2;
const PASS_CAND_MIN: usize = 8;
/// `ft8dec`'s early rejection (`nsync_min` = 7, `decode_cand`): a candidate of a pass after the first needs this many of the 21 Costas symbols read right in the
/// cells before its LLRs are made. The search's candidates all have at least 7 (it is the order the search sorts by), so with the cap above it rejects nothing and
/// costs nothing here (measured: a minimum of 9 or 11 with the cap changed the cost by 5 M and the hits by 0).
const PASS_MIN_HS: u8 = 7;

/// Carriers (cells of 3.125 Hz) either side of a newly subtracted signal that the next pass searches: `ft8dec`'s +-9 bins of 6.25 Hz (`ft8dec.c` 833-841).
const NEAR_CELLS: usize = 18;

/// The FT8 flow of the S3 at 8 kHz from the half-dB cells **with `ft8dec`'s subtraction passes**: pass 0 is [`decode_block_cells`](super::decode_block_cells)'s
/// (the search of `search`, the first `max_cand` candidates at their grid place, the retry at the estimated place); then, up to `passes` in all, each pass
/// subtracts every signal decoded so far from the audio **as it is read** (`ResidualSource`: no copy of the slot, a ring of 8 192 samples), makes the
/// cells of the residual, and searches and decodes **only the carriers within +-18 cells of the signals the previous pass added** (`ft8dec.c` 984-1010,
/// `round_` 830-911), at most `max_cand / 2` candidates (8 at least; a divergence from `ft8dec`) with `ft8dec`'s hard-sync minimum of 7 (`PASS_CAND_DIV`, `PASS_MIN_HS`); it stops when a pass adds nothing. `None` unless `rate.coarse_ft8lib()` (`Hz8000`, `fixed-point`). `passes` 1 is pass 0 alone.
///
/// Every decode reports the place of `View::refine` (`ft8dec.c` 874-882: the parabola on the energy of its 79 tones, the time through `tcal`), finer than
/// the grid's. **A deliberate divergence from WSJT-X** (the subtraction, the passes) and from `ft8dec` (the staircase after the spectra is the library's, as
/// in [`decode_block_cells`](super::decode_block_cells)). `snr_db` is [`SnrBaseline`](super::SnrBaseline)'s (against `jt9`'s: mean 0, SD 2.1 dB **in-sample**, OSD off). Peak memory: the cells of one pass (172 KB at 200-3000 Hz), the ring
/// and the signals' states (about 40 KB), the spectra of one candidate.
pub fn decode_block_cells_sic<S: AudioSample>(
    audio: &[S],
    rate: Ft8Rate,
    search: &GatedSearch,
    max_cand: usize,
    depth: DecodeDepth,
    passes: usize,
) -> Option<Vec<DecodeResult>> {
    // `cells` is the one store of the slot: every later pass writes its residual's cells into it (`search_near_into`)
    let (cands, mut cells) = coarse_sync_gated_cells(&mut SliceSource(audio), rate, search, 1)?;
    let tables = CellTables::new();
    // one worker and one scratch for every pass: made once (on a board they are the caller's: `CellsWorker::new`, `SicStorage`)
    let mut cs: alloc::boxed::Box<[[Cmplx<f32>; 8]; 79]> = vec![[Cmplx::<f32>::default(); 8]; 79]
        .try_into()
        .expect("79 x 8");
    let mut bp = alloc::boxed::Box::new(Ft8BpScratch::new());
    let mut worker = CellsWorker::new(&mut cs, &mut bp, &tables)
        .with_d_min_score(crate::ft8::decode_block::CELLS_D_MIN_SCORE);
    let mut storage = SicStorage::new(rate, sic_signal_capacity(max_cand, passes));
    Some(sic_passes(
        &mut SliceSource(audio),
        rate,
        search,
        max_cand,
        depth,
        passes,
        &cands,
        &mut cells,
        &tables,
        &mut worker,
        &mut storage.scratch(),
    ))
}

/// The passes of [`decode_block_cells_sic`] **over the caller's memory** (the incremental subtraction of `ft8dec.c`, icap-sdk 1ca9f04, MIT: see this module's
/// header), for a firmware whose producer has already made the first pass's candidates and cells
/// (`cands`, `cells`: [`coarse_sync_gated_cells`]'s, or the board's own: [`HalfDbCells::row_mut`](super::HalfDbCells::row_mut) and the search of the rows): the
/// `worker` (its staging block and BP scratch, [`CellsWorker::new`]), the `tables`, the `scratch` ([`SicStorage::scratch`], held for
/// [`sic_signal_capacity`] signals) and `cells` (rewritten by every later pass) are the caller's and are reused; `src` serves the slot's audio (read once for its gain
/// and once a pass). What it still allocates: the lists of candidates and signals (a few KB), the LLR step's small buffers (see
/// [`process_candidate_with_scratch`](super::process_candidate_with_scratch)) and `band_best`'s scores (about 56 KB a search). Panics if `scratch` is too small.
#[allow(clippy::too_many_arguments)]
pub fn sic_passes<A: PcmSource>(
    src: &mut A,
    rate: Ft8Rate,
    search: &GatedSearch,
    max_cand: usize,
    depth: DecodeDepth,
    passes: usize,
    cands: &[(SyncCandidate, u8)],
    cells: &mut HalfDbCells,
    tables: &CellTables,
    worker: &mut CellsWorker<'_>,
    scratch: &mut SicScratch<'_>,
) -> Vec<DecodeResult> {
    sic_passes_with(
        src,
        rate,
        search,
        max_cand,
        passes,
        cands,
        cells,
        tables,
        scratch,
        |cells, cands, max_cand, known| {
            worker.decode_round(cells, cands, max_cand, depth, RETRY_MIN_SHIFT, known);
        },
    )
}

/// [`sic_passes`] with the OSD fallback **deferred and capped in every round** ([`CellsWorker::decode_round_osd`]): each round (the first pass and every later one)
/// runs the BP staircase over its candidates, then the OSD for the best `osd_cap` attempts that failed it, and the OSD's decodes are subtracted with the others for the next
/// pass. `depth` must have `osd`. A divergence from WSJT-X and from `ft8dec` (the OSD at once for every failure); `osd_cap = 0` is `sic_passes` without OSD.
#[allow(clippy::too_many_arguments)]
pub fn sic_passes_osd<A: PcmSource>(
    src: &mut A,
    rate: Ft8Rate,
    search: &GatedSearch,
    max_cand: usize,
    depth: DecodeDepth,
    passes: usize,
    cands: &[(SyncCandidate, u8)],
    cells: &mut HalfDbCells,
    tables: &CellTables,
    worker: &mut CellsWorker<'_>,
    scratch: &mut SicScratch<'_>,
    osd_cap: usize,
) -> Vec<DecodeResult> {
    sic_passes_with(
        src,
        rate,
        search,
        max_cand,
        passes,
        cands,
        cells,
        tables,
        scratch,
        |cells, cands, max_cand, known| {
            worker.decode_round_osd(
                cells,
                cands,
                max_cand,
                depth,
                RETRY_MIN_SHIFT,
                known,
                osd_cap,
            );
        },
    )
}

/// [`sic_passes`] with the **decoding of a round left to the caller**: `round(cells, cands, max_cand, known)` must do what
/// [`CellsWorker::decode_round`] does (decode the first `max_cand` of `cands` from `cells`, with the retry at `RETRY_MIN_SHIFT`, and push each decode not already in `known`, in
/// candidate order). A firmware with two cores passes a closure that shares the candidates between its workers (each candidate is decoded from the same read-only `cells`
/// by [`CellsWorker::decode_candidate`], so the set and the order, once the results are merged by candidate index, are the sequential round's). Everything else (the subtraction,
/// the searches, the signals) stays on the calling core.
#[allow(clippy::too_many_arguments)]
pub fn sic_passes_with<A: PcmSource>(
    src: &mut A,
    rate: Ft8Rate,
    search: &GatedSearch,
    max_cand: usize,
    passes: usize,
    cands: &[(SyncCandidate, u8)],
    cells: &mut HalfDbCells,
    tables: &CellTables,
    scratch: &mut SicScratch<'_>,
    round: impl FnMut(&HalfDbCells, &[(SyncCandidate, u8)], usize, &mut Vec<Found>),
) -> Vec<DecodeResult> {
    sic_passes_with_known(
        src,
        rate,
        search,
        max_cand,
        passes,
        cands,
        cells,
        tables,
        scratch,
        Vec::new(),
        round,
    )
}

/// [`sic_passes_with`] for a slot of which **part is decoded already** (`known`: the decodes of the window path's early emit, from the cells as they were then): they are in `known` before the
/// first round, so the first round does not push them again and the subtraction of the first pass takes them out of the audio with the rest. **The caller leaves their candidates out of
/// `cands`**: a round decodes every candidate it is given and drops what is already known, so the saving is the decodes not made. The `SicScratch` must hold `known.len()` signals more
/// ([`sic_signal_capacity`] is for the flow's own). The results include `known`'s.
#[allow(clippy::too_many_arguments)]
pub fn sic_passes_with_known<A: PcmSource>(
    src: &mut A,
    rate: Ft8Rate,
    search: &GatedSearch,
    max_cand: usize,
    passes: usize,
    cands: &[(SyncCandidate, u8)],
    cells: &mut HalfDbCells,
    tables: &CellTables,
    scratch: &mut SicScratch<'_>,
    known: Vec<Found>,
    mut round: impl FnMut(&HalfDbCells, &[(SyncCandidate, u8)], usize, &mut Vec<Found>),
) -> Vec<DecodeResult> {
    assert!(
        scratch.st.len() >= sic_signal_capacity(max_cand, passes) + known.len(),
        "the SicScratch holds {} signals, this flow can decode {}",
        scratch.st.len(),
        sic_signal_capacity(max_cand, passes) + known.len()
    );
    let df = SAMPLE_RATE_HZ / super::types::NFFT_SPEC as f32;
    let (nstep, fs) = (rate.cells_nstep() as i64, rate.hz() as f32);
    let mut known = known;
    let mut sigs: Vec<SubSig> = Vec::new();

    let (whole, later_cap, gain_given) = (scratch.whole, scratch.later_cap, scratch.gain);
    // pass 0
    round(cells, cands, max_cand, &mut known);
    // the noise floor of the slot, from the complete cells of the first pass (the later passes overwrite the store with a residual)
    // the baseline over the rows that are in: the whole slot's when the store is complete (what `SnrBaseline::new` makes), the rows so far when the
    // SIC runs before the slot's end on a copy of the store as it is (`mfsk-serve`'s `slot_sic` at 13.4 s): a deliberate approximation there, which
    // `SnrBaseline::new` refuses in a debug build
    let base = {
        let mut acc = super::cells_flow::SnrBaselineAccum::new(cells);
        acc.add_rows(cells, tables, cells.filled_rows());
        acc.finish()
    };
    add_signals(
        &mut known,
        0,
        &View {
            claims: &[],
            cells,
            t: tables,
        },
        &base,
        &mut sigs,
        df,
        nstep,
        fs,
    );
    if let Some(thr) = whole {
        refine_places(src, &known, 0, &mut sigs, fs, thr);
    }

    // the slot's gain, from the audio (read only if a later pass needs it): the residual's peak is not above it, and a residual is not read for it
    let gain = (passes > 1).then(|| gain_given.unwrap_or_else(|| cell_spectrogram_gain(src)));
    let mut new_from = 0usize;
    // the whole-slot mode's residual, kept from pass to pass: each pass subtracts only the signals added since (`resid_done` of `sigs` are out of it)
    let (mut resid, mut resid_done): (Vec<i16>, usize) = (Vec::new(), 0);
    for pass in 1..passes {
        if sigs.len() == new_from {
            break; // the last pass added nothing
        }
        let near: Vec<f32> = sigs[new_from..].iter().map(|s| s.f0).collect();
        let before = sigs.len();
        let cands = if whole.is_some() {
            if resid.is_empty() {
                resid = vec![0i16; src.len()];
                src.read(0, &mut resid);
            }
            subtract_in_turn(&mut resid, rate, &mut sigs[resid_done..], scratch);
            resid_done = sigs.len();
            search_near_into(
                &mut SliceSource(&resid),
                rate,
                search,
                gain.expect("passes > 1"),
                &near,
                NEAR_CELLS,
                cells,
            )
        } else {
            let mut residual = ResidualSource::new(src, rate, &mut sigs, scratch);
            let cands = search_near_into(
                &mut residual,
                rate,
                search,
                gain.expect("passes > 1"),
                &near,
                NEAR_CELLS,
                cells,
            );
            residual.finish();
            cands
        };
        // `ft8dec.c` 857-862: a candidate farther than 9 bins (56.25 Hz) from every new signal is skipped, with the frequencies as corrected by the pass: the
        // mask of `search_near` is made before the correction (under 0.78 Hz) and keeps the +-18 cells inclusive, which can reach 57.8 Hz
        let cands: Vec<_> = cands
            .into_iter()
            .filter(|(c, _)| {
                sigs[new_from..before]
                    .iter()
                    .any(|s| (c.freq_hz - s.f0).abs() < 9.0 * TONE_HZ)
            })
            .collect();
        let view = View {
            claims: &[],
            cells,
            t: tables,
        };
        let first_new = known.len();
        let cands: Vec<_> = cands.into_iter().filter(|c| c.1 >= PASS_MIN_HS).collect();
        round(
            cells,
            &cands,
            {
                let cap = (max_cand / PASS_CAND_DIV).max(PASS_CAND_MIN).min(max_cand);
                match later_cap {
                    Some(n) if pass >= 2 => cap.min(n),
                    _ => cap,
                }
            },
            &mut known,
        );
        let sig_from = sigs.len();
        add_signals(
            &mut known, first_new, &view, &base, &mut sigs, df, nstep, fs,
        );
        if let Some(thr) = whole {
            refine_places(src, &known[first_new..], sig_from, &mut sigs, fs, thr);
        }
        new_from = before;
    }
    known.into_iter().map(|f| f.res).collect()
}

/// `sigs` subtracted from `audio` in place **in their order where they overlap**: each signal is fitted on what the earlier signals within [`OVERLAP_HZ`] of it
/// left. Signals farther apart than that do not bias each other's fit (their references are orthogonal over a symbol), so they are taken together: signal `i`
/// goes in round `1 + ` the latest round of an earlier signal it overlaps (0 if none), and each round is one [`ResidualSource`] over the span its signals
/// cover, from a whole number of half symbols (the chunks fall where they fall over the whole slot: from elsewhere 5 of the 60 slots' decodes moved). A
/// round's frequencies are corrected by its source's `finish`, as the streamed pass corrects them all. Rounds in a slot: the depth of the overlap (a few),
/// not the number of signals.
fn subtract_in_turn(
    audio: &mut [i16],
    rate: Ft8Rate,
    sigs: &mut [SubSig],
    scratch: &mut SicScratch<'_>,
) {
    const CHUNK: usize = 3072;
    let nsps = rate.nsps() as i64;
    let half = nsps / 2;
    let mut round = vec![0usize; sigs.len()];
    for i in 0..sigs.len() {
        round[i] = (0..i)
            .filter(|&j| (sigs[j].f0 - sigs[i].f0).abs() < OVERLAP_HZ)
            .map(|j| round[j] + 1)
            .max()
            .unwrap_or(0);
    }
    let rounds = round.iter().max().map_or(0, |r| r + 1);
    let mut group: Vec<SubSig> = Vec::new();
    let mut out = Vec::new();
    for r in 0..rounds {
        group.clear();
        group.extend(
            sigs.iter()
                .zip(&round)
                .filter(|(_, g)| **g == r)
                .map(|(s, _)| s.clone()),
        );
        let first = group.iter().map(|s| s.t0).min().unwrap_or(0);
        let last = group.iter().map(|s| s.t0).max().unwrap_or(0);
        let lo = ((first - nsps).div_euclid(half) * half).clamp(0, audio.len() as i64) as usize;
        let hi = (last + (NN as i64 + 1) * nsps).clamp(0, audio.len() as i64) as usize;
        if hi <= lo {
            continue;
        }
        for s in group.iter_mut() {
            s.t0 -= lo as i64;
        }
        out.clear();
        out.resize(hi - lo, 0i16);
        {
            let mut inner = SliceSource(&audio[lo..hi]);
            let mut src = ResidualSource::new(&mut inner, rate, &mut group, scratch);
            for (k, c) in out.chunks_mut(CHUNK).enumerate() {
                src.read((k * CHUNK) as i64, c);
            }
            src.finish();
        }
        audio[lo..hi].copy_from_slice(&out);
        for (s, g) in sigs
            .iter_mut()
            .zip(&round)
            .filter(|(_, g)| **g == r)
            .map(|(s, _)| s)
            .zip(&group)
        {
            s.f0 = g.f0;
        }
    }
}

/// Carriers closer than this are fitted one after the other by [`subtract_in_turn`]. Their tones span 50 Hz (8 of 6.25 Hz), but the 60 slots
/// (2 passes, +10 dB refined) gave 1 236 at 60 Hz, 1 236 at 100, 1 242 at 200, 1 243 at 400 and 1 246 in turn for every signal: 200 Hz.
const OVERLAP_HZ: f32 = 200.0;

/// The fitted power of a frame whose symbol 0 starts at `x[at]`: the sum over the 79 symbols of `|sum_n x e^{-j w_k n}|^2`, `w_k` the symbol's tone
/// (no GFSK shaping: the peak, not the depth, is what is wanted).
fn frame_power(x: &[i16], at: usize, f0: f32, tones: &[u8; NN], fs: f32, nsps: usize) -> f64 {
    let mut p = 0.0f64;
    for (k, &t) in tones.iter().enumerate() {
        // a phasor in f32 over one symbol (1 280 steps at 8 kHz: its length drifts by under 1e-4)
        let w = core::f32::consts::TAU * (f0 + TONE_HZ * f32::from(t)) / fs;
        let (cr, ci) = (crate::engine::trig::cosf(w), -crate::engine::trig::sinf(w));
        let (mut zr, mut zi, mut ar, mut ai) = (1.0f32, 0.0f32, 0.0f32, 0.0f32);
        for &v in x.iter().skip(at + k * nsps).take(nsps) {
            let v = f32::from(v);
            ar += v * zr;
            ai += v * zi;
            let nr = zr * cr - zi * ci;
            zi = zr * ci + zi * cr;
            zr = nr;
        }
        p += f64::from(ar * ar + ai * ai);
    }
    p
}

/// `sigs[sig_from + i]` refined ([`refine_one`]) for each `known[i]` at `thr` dB or more.
fn refine_places<A: PcmSource>(
    src: &mut A,
    known: &[Found],
    sig_from: usize,
    sigs: &mut [SubSig],
    fs: f32,
    thr: f32,
) {
    for (i, f) in known.iter().enumerate() {
        if f.res.snr_db >= thr {
            refine_one(src, &mut sigs[sig_from + i], fs);
        }
    }
}

/// A signal's frame start from the slot's audio: [`frame_power`] at the decode's place and 2.5 ms either side, and at the vertex of the parabola through the
/// three (within 7.5 ms); the best of the four. The place `View::refine` gives is 2-4.6 ms rms off on one station a slot (`ft8sim`, +20 dB, AWGN to CCIR poor),
/// which leaves the subtraction 2-8 dB shallower than at the true place.
fn refine_one<A: PcmSource>(src: &mut A, sg: &mut SubSig, fs: f32) {
    let nsps = (fs * 0.16) as usize;
    let h = (fs * 0.0025) as i64;
    let mut buf = vec![0i16; NN * nsps + 6 * h as usize];
    src.read(sg.t0 - 3 * h, &mut buf);
    let pw = |d: i64| frame_power(&buf, (3 * h + d) as usize, sg.f0, &sg.tones, fs, nsps);
    let (em, e0, ep) = (pw(-h), pw(0), pw(h));
    let mut best = [(-h, em), (0, e0), (h, ep)]
        .into_iter()
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap_or((0, e0));
    let curv = em - 2.0 * e0 + ep;
    if curv < 0.0 {
        let v = ((0.5 * (em - ep) / curv) * h as f64).round() as i64;
        let v = v.clamp(-3 * h, 3 * h);
        if v != -h && v != 0 && v != h {
            let ev = pw(v);
            if ev > best.1 {
                best = (v, ev);
            }
        }
    }
    sg.t0 += best.0;
}

/// For each decode from `from` on: its place by [`View::refine`] (the decode reports it) and a [`SubSig`] for the next pass's subtraction.
fn add_signals(
    known: &mut [Found],
    from: usize,
    view: &View<'_>,
    base: &super::cells_flow::SnrBaseline,
    sigs: &mut Vec<SubSig>,
    df: f32,
    nstep: i64,
    fs: f32,
) {
    for f in &mut known[from..] {
        let mut tones = [0u8; NN];
        tones.copy_from_slice(&message_to_tones::<crate::ft8::Ft8>(f.res.message77()));
        let (f0, t0) = view.refine(f.grid, &tones, df, nstep);
        f.res.freq_hz = f0;
        f.res.dt_sec = t0 as f32 / fs - 0.5 + crate::ft8::refine_fine::XDT_OFFSET_S;
        // the SNR on the cells of this pass (a later pass's are a residual: the signal itself is intact), against the baseline of the first pass's
        f.res.snr_db = base.snr_db(view.cells, view.t, f.grid, &tones);
        sigs.push(SubSig { f0, t0, tones });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::tx::{message_to_tones, synthesize_i16};
    use crate::ft8::Ft8;
    use crate::msg::wsjt77::pack77;

    const FS: usize = 8000;

    /// A 15 s slot of 8 kHz with the signals `(call1, call2, report, tone-0 Hz, DT s, amplitude)`, and the `SubSig`s that describe them.
    fn slot(signals: &[(&str, &str, &str, f32, f32, i16)]) -> (Vec<i16>, Vec<SubSig>) {
        let mut v = vec![0f32; 15 * FS];
        let mut sigs = Vec::new();
        for &(a, b, c, f, dt, amp) in signals {
            let tones = message_to_tones::<Ft8>(&pack77(a, b, c).unwrap());
            let pcm = synthesize_i16::<Ft8>(&tones, FS as u32, f, amp);
            let at = ((0.5 + dt) * FS as f32).round() as i64;
            for (i, &s) in pcm.iter().enumerate() {
                let idx = at + i as i64;
                if idx >= 0 && (idx as usize) < v.len() {
                    v[idx as usize] += s as f32;
                }
            }
            let mut t = [0u8; NN];
            t.copy_from_slice(&tones);
            sigs.push(SubSig {
                f0: f,
                t0: at,
                tones: t,
            });
        }
        (v.iter().map(|&x| x.round() as i16).collect(), sigs)
    }

    fn residual(audio: &[i16], sigs: &[SubSig], chunk: usize) -> Vec<i16> {
        let mut src = SliceSource(audio);
        let mut sigs = sigs.to_vec();
        let mut storage = SicStorage::new(Ft8Rate::Hz8000, sigs.len());
        let mut mem = storage.scratch();
        let mut r = ResidualSource::new(&mut src, Ft8Rate::Hz8000, &mut sigs, &mut mem);
        let mut out = vec![0i16; audio.len()];
        for (i, c) in out.chunks_mut(chunk).enumerate() {
            r.read((i * chunk) as i64, c);
        }
        out
    }

    /// How much of a decoded signal's own energy is left, per symbol, at its transmitted tone: the sum over the 79 symbols of the squared complex correlation of `x` with the tone
    /// (`f0 + 6.25 tone`) over the symbol that starts at sample `t0 + k nsps`. A ratio of two of these (after / before) is the depth of a subtraction **for that signal only**:
    /// the neighbours' energy is in both and cancels.
    fn tone_energy(x: &[i16], fs: f64, f0: f64, t0: i64, tones: &[u8; NN]) -> f64 {
        tone_energy_by_symbol(x, fs, f0, t0, tones).iter().sum()
    }

    /// [`tone_energy`] symbol by symbol.
    fn tone_energy_by_symbol(x: &[i16], fs: f64, f0: f64, t0: i64, tones: &[u8; NN]) -> Vec<f64> {
        let nsps = (fs * 0.16).round() as usize;
        let mut out = Vec::with_capacity(NN);
        for (k, &t) in tones.iter().enumerate() {
            let w = 2.0 * core::f64::consts::PI * (f0 + 6.25 * t as f64) / fs;
            let (mut re, mut im) = (0.0, 0.0);
            let start = t0 + (k * nsps) as i64;
            for n in 0..nsps {
                let i = start + n as i64;
                if i >= 0 && (i as usize) < x.len() {
                    let v = x[i as usize] as f64;
                    re += v * (w * n as f64).cos();
                    im -= v * (w * n as f64).sin();
                }
            }
            out.push(re * re + im * im);
        }
        out
    }

    /// The depth of this module's subtraction (`ResidualSource`, 8 kHz, streaming) against the faithful pipeline's (`subtract_tones_lpf_refine_dt` after `refine_freq`, 12 kHz, as `ft8_decode.f90`'s
    /// `subtractft8` does) **for the same decoded signals** of the 22 real recordings and `qso3_busy`: each signal's own tone energy left, in dB, by SNR band (printed with `--nocapture`).
    /// Measured 2026-11-28 on 274 signals: **-13.9 / -16.7 / -19.7 / -21.3 / -24.9 dB** left (bands -30..-15, -15..-8, -8..0, 0..8, 8..40 dB) against the faithful -14.1 / -16.0 / -20.8 / -22.9 / -26.7:
    /// at most 1.8 dB shallower. **Fails if** the mean depth of a band is more than 3 dB shallower than the faithful one (a phase or timing error in the reference, the correlation or the lag), or
    /// if the strong signals (+8 dB and up) are not taken below -20 dB: the SIC is what the late path's recall rests on (278 -> 324 of `jt9`'s 402).
    #[test]
    #[cfg(feature = "fft-rustfft")]
    fn depth_against_the_faithful_subtraction() {
        use crate::engine::dsp::resample::resample_to_8k;
        use crate::engine::dsp::subtract::{
            GfskParams, SubtractCfg, refine_freq, subtract_tones_lpf_refine_dt,
        };
        let cfg = SubtractCfg {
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
        };
        let mut names: Vec<String> = [
            "191111_110115",
            "191111_110130",
            "191111_110145",
            "191111_110200",
            "191111_110215",
            "191111_110615",
            "191111_110630",
            "191111_110645",
            "191111_110700",
            "qso3_busy",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        names.extend((1..=13).map(|i| format!("websdr_test{i}")));
        let rate = Ft8Rate::Hz8000;
        let df = SAMPLE_RATE_HZ / super::super::types::NFFT_SPEC as f32;
        let (nstep, fs) = (rate.cells_nstep() as i64, rate.hz() as f32);
        // (snr, depth cells, depth faithful)
        let mut rows: Vec<(f32, f64, f64)> = Vec::new();
        // by symbol position bucket: (energy before, after cells, after faithful), signals of +0 dB and up
        let buckets = [(0usize, 7usize), (7, 14), (14, 36), (36, 72), (72, 79)];
        let mut pos: Vec<Vec<(f64, f64)>> = vec![Vec::new(); 5];
        for name in &names {
            let path = format!(
                "{}/../embedded-poc/assets/{name}.wav",
                env!("CARGO_MANIFEST_DIR")
            );
            let Ok(w) = std::fs::read(&path) else {
                continue;
            };
            let a12: Vec<i16> = w[44..]
                .as_chunks::<2>()
                .0
                .iter()
                .take(180_000)
                .map(|b| i16::from_le_bytes(*b))
                .collect();
            let a8 = resample_to_8k(&a12, 12_000);
            let search = GatedSearch::new(200.0, 3000.0, 1.3, 30);
            let (cands, cells) =
                coarse_sync_gated_cells(&mut SliceSource(&a8), rate, &search, 1).unwrap();
            let tables = CellTables::new();
            let mut cs: alloc::boxed::Box<[[Cmplx<f32>; 8]; 79]> =
                vec![[Cmplx::<f32>::default(); 8]; 79].try_into().unwrap();
            let mut bp = alloc::boxed::Box::new(Ft8BpScratch::new());
            let mut worker = CellsWorker::new(&mut cs, &mut bp, &tables)
                .with_d_min_score(crate::ft8::decode_block::CELLS_D_MIN_SCORE);
            let mut known: Vec<Found> = Vec::new();
            worker.decode_round(
                &cells,
                &cands,
                30,
                DecodeDepth::EMBEDDED,
                RETRY_MIN_SHIFT,
                &mut known,
            );
            let base = crate::ft8::decode_block::SnrBaseline::new(&cells, &tables);
            let mut sigs = Vec::new();
            add_signals(
                &mut known,
                0,
                &View {
                    claims: &[],
                    cells: &cells,
                    t: &tables,
                },
                &base,
                &mut sigs,
                df,
                nstep,
                fs,
            );
            let r8 = residual(&a8, &sigs, 3072);
            let mut r12 = a12.clone();
            for sg in &sigs {
                let dt = sg.t0 as f32 / 8000.0 - 0.5;
                let f0 = refine_freq(&r12, &sg.tones, sg.f0, dt, &cfg, 2.5, 0.1);
                subtract_tones_lpf_refine_dt(&mut r12, &sg.tones, f0, dt, &cfg, 2000, true);
            }
            for (i, sg) in sigs.iter().enumerate() {
                let (f0, t8) = (sg.f0 as f64, sg.t0);
                let before8 = tone_energy(&a8, 8000.0, f0, t8, &sg.tones);
                let after8 = tone_energy(&r8, 8000.0, f0, t8, &sg.tones);
                let t12 = t8 * 3 / 2;
                let before12 = tone_energy(&a12, 12000.0, f0, t12, &sg.tones);
                let after12 = tone_energy(&r12, 12000.0, f0, t12, &sg.tones);
                rows.push((
                    known[i].res.snr_db,
                    10.0 * (after8 / before8).log10(),
                    10.0 * (after12 / before12).log10(),
                ));
                if known[i].res.snr_db >= 0.0 {
                    let b8 = tone_energy_by_symbol(&a8, 8000.0, f0, t8, &sg.tones);
                    let a8s = tone_energy_by_symbol(&r8, 8000.0, f0, t8, &sg.tones);
                    let b12 = tone_energy_by_symbol(&a12, 12000.0, f0, t12, &sg.tones);
                    let a12s = tone_energy_by_symbol(&r12, 12000.0, f0, t12, &sg.tones);
                    for (bi, &(lo, hi)) in buckets.iter().enumerate() {
                        let sum = |v: &[f64]| v[lo..hi].iter().sum::<f64>();
                        pos[bi].push((
                            10.0 * (sum(&a8s) / sum(&b8)).log10(),
                            10.0 * (sum(&a12s) / sum(&b12)).log10(),
                        ));
                    }
                }
            }
        }
        std::println!(
            "by symbol position (signals of +0 dB and up): energy left of the signal's own tone, cells / faithful"
        );
        for (bi, &(lo, hi)) in buckets.iter().enumerate() {
            let med = |mut v: Vec<f64>| {
                v.sort_by(|a, b| a.partial_cmp(b).unwrap());
                v[v.len() / 2]
            };
            let fin: Vec<&(f64, f64)> = pos[bi]
                .iter()
                .filter(|p| p.0.is_finite() && p.1.is_finite())
                .collect();
            let (mc, mf) = (
                med(fin.iter().map(|p| p.0).collect()),
                med(fin.iter().map(|p| p.1).collect()),
            );
            std::println!(
                "  symbols {lo:2}..{hi:2}: median over {} signals: cells {mc:6.1} dB   faithful {mf:6.1} dB",
                fin.len()
            );
            // no run of symbols may be left much worse than the faithful subtraction leaves it (the start of a signal, where the amplitude estimate has no history, included)
            assert!(
                mc <= mf + 6.0 && mc <= -15.0,
                "symbols {lo}..{hi}: the cells flow leaves {mc:.1} dB, the faithful subtraction {mf:.1} dB"
            );
        }
        let med = |v: &mut Vec<f64>| {
            v.sort_by(|a, b| a.partial_cmp(b).unwrap());
            v[v.len() / 2]
        };
        std::println!("signals {}", rows.len());
        std::println!(
            "SNR bin        n   cells subtraction: mean / median dB left   faithful: mean / median"
        );
        for (lo, hi) in [
            (-30.0, -15.0),
            (-15.0, -8.0),
            (-8.0, 0.0),
            (0.0, 8.0),
            (8.0, 40.0),
        ] {
            let sel: Vec<&(f32, f64, f64)> =
                rows.iter().filter(|r| r.0 >= lo && r.0 < hi).collect();
            if sel.is_empty() {
                continue;
            }
            let (mut c, mut f): (Vec<f64>, Vec<f64>) = (
                sel.iter().map(|r| r.1).collect(),
                sel.iter().map(|r| r.2).collect(),
            );
            let (mc, mf) = (
                c.iter().sum::<f64>() / c.len() as f64,
                f.iter().sum::<f64>() / f.len() as f64,
            );
            std::println!(
                "{lo:+5.0}..{hi:+4.0}  {:4}      {mc:7.1} / {:7.1}                      {mf:7.1} / {:7.1}",
                sel.len(),
                med(&mut c),
                med(&mut f)
            );
            assert!(
                mc <= mf + 3.0,
                "SNR {lo}..{hi}: the cells flow leaves {mc:.1} dB, the faithful subtraction {mf:.1} dB"
            );
            if lo >= 8.0 {
                assert!(mc <= -20.0, "strong signals are left at {mc:.1} dB");
            }
        }
        assert!(rows.len() >= 250, "signals measured: {}", rows.len());
    }

    fn energy(x: &[i16]) -> f64 {
        x.iter().map(|&v| (v as f64) * (v as f64)).sum()
    }

    /// dB of the residual's energy against the original's, over the span of the signal that starts at sample `t0`.
    fn left_db(orig: &[i16], res: &[i16], t0: i64) -> f64 {
        let (a, b) = (t0 as usize, (t0 as usize + NN * 1280).min(orig.len()));
        10.0 * (energy(&res[a..b]) / energy(&orig[a..b])).log10()
    }

    /// The subtraction of one clean signal at its true place leaves less than -25 dB of it, and with the place 1.5 Hz and 40 ms off it still removes
    /// more than half the energy: the **reference** (a signal synthesised by the library's own GFSK, whose tones and place are known) is what is
    /// checked against, not the code's own correlation. **Fails if** the reference phase (`ph_inc`, the sine table), the GFSK transition (`GSTEP`),
    /// the interpolation of the amplitude between symbol centres or the lag is wrong (each mutation-checked).
    #[test]
    fn a_clean_signal_is_removed_and_a_misplaced_one_mostly() {
        let (a, sigs) = slot(&[("CQ", "K1ABC", "FN42", 1500.0, 0.3, 8000)]);
        let r = residual(&a, &sigs, 3072);
        let on = left_db(&a, &r, sigs[0].t0);
        assert!(on < -25.0, "{on:.1} dB left at the true place");
        let mut off = sigs.clone();
        off[0].f0 += 1.5;
        off[0].t0 += 320;
        let r = residual(&a, &off, 3072);
        let l = left_db(&a, &r, sigs[0].t0);
        assert!(l < -3.0, "{l:.1} dB left 1.5 Hz and 40 ms off");
    }

    /// Two signals 60 Hz apart (their tones do not share frequencies), overlapping in time: both are removed. **Fails if** a signal's subtraction reads another's correlation (the state
    /// is per signal) or the ring mixes the two.
    #[test]
    fn two_overlapping_signals_are_both_removed() {
        let (a, sigs) = slot(&[
            ("CQ", "K1ABC", "FN42", 1500.0, 0.3, 8000),
            ("K1ABC", "W9XYZ", "-12", 1560.0, 0.1, 5000),
        ]);
        let r = residual(&a, &sigs, 3072);
        for s in &sigs {
            let l = left_db(&a, &r, s.t0);
            assert!(l < -20.0, "{l:.1} dB left of the signal at {} Hz", s.f0);
        }
        // and with no signals the audio is served as it is
        let same = residual(&a, &[], 1000);
        assert_eq!(same, a);
    }

    /// Two signals sharing tones (12.5 Hz apart, overlapping in time, the second 12 dB under the first), both at their true places: fitted together on the input
    /// (the streamed pass) each signal's amplitude takes some of the other's energy; fitted in turn ([`subtract_in_turn`]: the second on what the first left)
    /// they come out deeper. **Fails if** the in-turn residual is not 6 dB under the joint one, or a round is not subtracted (the second signal alone left).
    #[test]
    fn signals_sharing_tones_come_out_deeper_fitted_in_turn() {
        let (a, sigs) = slot(&[
            ("CQ", "K1ABC", "FN42", 1500.0, 0.3, 8000),
            ("K1ABC", "W9XYZ", "-12", 1512.5, 0.42, 2000),
        ]);
        let joint = residual(&a, &sigs, 3072);
        let mut turn = a.clone();
        let mut s2 = sigs.clone();
        let mut storage = SicStorage::new(Ft8Rate::Hz8000, 2);
        subtract_in_turn(&mut turn, Ft8Rate::Hz8000, &mut s2, &mut storage.scratch());
        let (lj, lt) = (
            left_db(&a, &joint, sigs[0].t0),
            left_db(&a, &turn, sigs[0].t0),
        );
        std::println!("joint {lj:.1} dB, in turn {lt:.1} dB");
        assert!(lt < lj - 6.0, "in turn {lt:.1} dB, joint {lj:.1} dB");
        // the two are in different rounds (12.5 Hz apart), and both are out
        assert!(lt < -25.0, "in turn {lt:.1} dB");
    }

    /// [`refine_one`] brings a start given 2.5 ms (20 samples) early or 3.75 ms late back to within 4 samples (0.5 ms) of the true one, on a clean signal
    /// and beside a neighbour sharing its tones. **Fails if** the fitted power or the parabola's vertex is wrong (a sign: the start would move away).
    #[test]
    fn refine_one_finds_the_start() {
        let (a, sigs) = slot(&[
            ("CQ", "K1ABC", "FN42", 1500.0, 0.3, 8000),
            ("K1ABC", "W9XYZ", "-12", 1512.5, 0.42, 4000),
        ]);
        for off in [-20i64, 30] {
            let mut sg = sigs[0].clone();
            sg.t0 += off;
            refine_one(&mut SliceSource(&a), &mut sg, FS as f32);
            assert!(
                (sg.t0 - sigs[0].t0).abs() <= 4,
                "given {off} samples off: {} off",
                sg.t0 - sigs[0].t0
            );
        }
    }

    /// The residual does not depend on how it is read: chunks of 100, 777 and 3 072 samples give the same samples. **Fails if** a sample is served
    /// before the lag has finished subtracting it (a small read would then see the unsubtracted audio).
    #[test]
    fn the_residual_does_not_depend_on_the_read_size() {
        let (a, sigs) = slot(&[("CQ", "K1ABC", "FN42", 1500.0, 0.3, 8000)]);
        let big = residual(&a, &sigs, 3072);
        assert_eq!(big, residual(&a, &sigs, 777));
        assert_eq!(big, residual(&a, &sigs, 100));
        assert_ne!(big, a, "something was subtracted");
    }

    /// The frequency correction from the symbol phase steps pulls a signal 0.6 Hz off (a phase step of 35 degrees a symbol) to within 0.2 Hz of the
    /// truth, either way. It applies only below 45 degrees (`|pi| < pr`, about 0.78 Hz): `ft8dec`'s own limit. **Fails if** the sign or the scale of
    /// `f0 += (pi / pr) fs / (2 pi block)` is wrong.
    #[test]
    fn the_phase_steps_correct_the_frequency() {
        let (a, sigs) = slot(&[("CQ", "K1ABC", "FN42", 1500.0, 0.3, 8000)]);
        for off in [0.6f32, -0.6] {
            let mut fixed = sigs.clone();
            fixed[0].f0 += off;
            let mut src = SliceSource(&a);
            let mut storage = SicStorage::new(Ft8Rate::Hz8000, fixed.len());
            let mut mem = storage.scratch();
            let mut r = ResidualSource::new(&mut src, Ft8Rate::Hz8000, &mut fixed, &mut mem);
            let mut out = vec![0i16; a.len()];
            for (i, c) in out.chunks_mut(3072).enumerate() {
                r.read((i * 3072) as i64, c);
            }
            r.finish();
            assert!(
                (fixed[0].f0 - 1500.0).abs() < 0.2,
                "{} Hz after correcting {} Hz",
                fixed[0].f0,
                1500.0 + off
            );
        }
    }

    fn noisy(mut a: Vec<i16>, sd: f32, seed: u64) -> Vec<i16> {
        let mut st = seed;
        for x in a.iter_mut() {
            let mut g = 0.0f32;
            for _ in 0..12 {
                st = st
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                g += ((st >> 40) as f32) / (1u64 << 24) as f32;
            }
            *x = (*x as f32 + (g - 6.0) * sd)
                .round()
                .clamp(-32768.0, 32767.0) as i16;
        }
        a
    }

    fn depth() -> DecodeDepth {
        DecodeDepth {
            osd: true,
            ..DecodeDepth::EMBEDDED
        }
    }

    fn search() -> GatedSearch {
        GatedSearch::new(200.0, 3000.0, 1.3, 30)
    }

    fn texts(out: &[DecodeResult]) -> Vec<alloc::string::String> {
        let mut t: Vec<_> = out
            .iter()
            .filter_map(|d| crate::msg::wsjt77::unpack77(d.message77()))
            .collect();
        t.sort();
        t
    }

    /// A signal the strong one next to it hides is decoded by the second pass and not by the first: a strong station (amplitude 12 000) and a weak one
    /// (1 200, 20 dB down) 12.5 Hz above it (two tone spacings), noise sd 1 500. Pass 1 finds the strong one only; two passes find both. **Fails if** the
    /// subtraction leaves the strong signal's energy where the weak one is (the residual's search finds nothing new), removes the weak one with it, or the
    /// next pass does not search near what was subtracted (`NEAR_CELLS`).
    #[test]
    fn the_second_pass_decodes_a_signal_the_strong_one_hid() {
        let (a, _) = slot(&[
            ("CQ", "K1ABC", "FN42", 1500.0, 0.2, 12000),
            ("K1ABC", "W9XYZ", "-12", 1512.5, 0.2, 1200),
        ]);
        let a = noisy(a, 1500.0, 7);
        let one = decode_block_cells_sic(&a, Ft8Rate::Hz8000, &search(), 30, depth(), 1).unwrap();
        assert_eq!(texts(&one), ["CQ K1ABC FN42"], "pass 1 alone");
        let two = decode_block_cells_sic(&a, Ft8Rate::Hz8000, &search(), 30, depth(), 2).unwrap();
        assert_eq!(
            texts(&two),
            ["CQ K1ABC FN42", "K1ABC W9XYZ -12"],
            "two passes"
        );
    }

    /// One pass is `decode_block_cells`'s decodes (the same messages; the places differ: this flow reports the refined place), and `None` at 12 kHz.
    /// **Fails if** pass 0 changes what is decoded or the rate gate is dropped.
    #[test]
    fn one_pass_is_the_cells_flow() {
        let signals = [
            ("CQ", "K1ABC", "FN42", 700.0f32, 0.2f32, 6000i16),
            ("K1ABC", "W9XYZ", "-12", 1500.3, 0.9, 5000),
            ("CQ", "JA1ABC", "PM95", 2300.7, -0.6, 5000),
        ];
        let a = noisy(slot(&signals).0, 1500.0, 11);
        let sic = decode_block_cells_sic(&a, Ft8Rate::Hz8000, &search(), 15, depth(), 1).unwrap();
        let cells =
            super::super::decode_block_cells(&a, Ft8Rate::Hz8000, &search(), 15, depth()).unwrap();
        assert_eq!(texts(&sic), texts(&cells));
        assert_eq!(texts(&sic).len(), 3);
        assert!(decode_block_cells_sic(&a, Ft8Rate::Hz12000, &search(), 15, depth(), 2).is_none());
    }

    /// A decode reports the refined place: a clean signal at 1501.2 Hz, DT 0.23 s (0.38 cell and 0.38 row off the grid) is reported within 0.5 Hz and
    /// 15 ms of the truth (the library's DT carries its -5 ms offset), where the grid is 1.2 Hz and 30 ms off. **Fails if** the parabola, `tcal` or
    /// the conversion to Hz and samples is wrong.
    #[test]
    fn a_decode_reports_the_refined_place() {
        let (a, _) = slot(&[("CQ", "K1ABC", "FN42", 1501.2, 0.23, 8000)]);
        let a = noisy(a, 1500.0, 3);
        let out = decode_block_cells_sic(&a, Ft8Rate::Hz8000, &search(), 15, depth(), 1).unwrap();
        assert_eq!(out.len(), 1);
        let d = &out[0];
        assert!((d.freq_hz - 1501.2).abs() <= 0.5, "{} Hz", d.freq_hz);
        assert!(
            (d.dt_sec - (0.23 + crate::ft8::refine_fine::XDT_OFFSET_S)).abs() <= 0.015,
            "{} s",
            d.dt_sec
        );
    }

    /// A signal whose amplitude changes along it (a slow ramp from 1 to 5 and a 0.78 Hz swell of 80 %, a start that is not a multiple of 640 samples) is
    /// removed to under -24 dB (measured -27.8). **Fails if** the interpolation reads the wrong neighbour symbol (`k1`: -20.2 dB, caught). It does **not**
    /// pin the slope of the ramp (`dar`, `dai` set to 0 costs 1.1 dB) or the recompute at `wi == half` (no change: the interpolation is not what limits
    /// the depth here, the GFSK reference and the table are): found by mutation, stated.
    #[test]
    fn a_fading_signal_is_removed_and_the_next_symbol_is_the_one_interpolated_to() {
        let tones = message_to_tones::<Ft8>(&pack77("CQ", "K1ABC", "FN42").unwrap());
        let pcm = synthesize_i16::<Ft8>(&tones, FS as u32, 1500.0, 2500);
        // a start that is not a multiple of a half symbol (640 samples): the amplitude is recomputed mid-chunk at `wi == half`, not only at a chunk's start
        let at = ((0.5 + 0.3375) * FS as f32).round() as i64;
        let mut v = vec![0i16; 15 * FS];
        let n = pcm.len() as f32;
        for (i, &x) in pcm.iter().enumerate() {
            let g = 1.0
                + 0.8 * (core::f32::consts::TAU * 0.78 * i as f32 / FS as f32).sin()
                + 4.0 * i as f32 / n;
            v[at as usize + i] = (x as f32 * g).round().clamp(-32768.0, 32767.0) as i16;
        }
        let mut t = [0u8; NN];
        t.copy_from_slice(&tones);
        let sigs = [SubSig {
            f0: 1500.0,
            t0: at,
            tones: t,
        }];
        let r = residual(&v, &sigs, 3072);
        let l = left_db(&v, &r, at);
        assert!(l < -24.0, "{l:.1} dB left of a fading signal");
    }
}
