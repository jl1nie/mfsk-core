// SPDX-License-Identifier: GPL-3.0-only
//! One candidate: the refinement and the symbol spectra by a direct DFT of the audio, the gate, the decoder's ladder.

use alloc::vec;
use alloc::vec::Vec;

use crate::engine::trig;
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
use super::{Ft4Rate, NSPS};

/// BP iterations: `ft4_decode.f90:194` (the faithful path's value for FT4).
const BP_MAX_ITER: u32 = 40;
/// Radians a sample of tone `t` above carrier `f` at `rate`.
fn tone_w(f: f32, t: usize, rate: Ft4Rate) -> f32 {
    let df = rate.hz() as f32 / rate.nsps() as f32;
    -core::f32::consts::TAU * (f + t as f32 * df) / rate.hz() as f32
}

/// The slot's audio as the worker reads it: one symbol at a time, sample 0 the slot's start. A receiver that keeps the slot outside
/// the decoder's memory (on an SD card, in SDRAM: `docs/notes/ICAP_FIT.md`) implements it over that store, and a candidate's decode
/// reads 119 symbols of `nsps` samples (16 for the refinement, 103 for the spectra), nothing else. `&[i16]` is the slot in memory.
pub trait Ft4Audio {
    /// Samples in the slot. A symbol that reaches past it (or starts before 0) is not read: it counts as missing, as a symbol off the
    /// slot always has.
    fn len(&self) -> usize;
    /// Whether the slot has no sample.
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Copy the samples `start .. start + out.len()` (all inside `0 .. len()`) into `out`.
    fn read(&mut self, start: usize, out: &mut [i16]);
    /// The samples `start .. start + out.len()` as f32 (what the DFT reads). The default reads them through [`read`](Self::read) 64
    /// at a time on the stack; a slot in memory converts in place (`&[i16]`'s: no copy, the cost the worker had before this trait).
    fn read_f32(&mut self, start: usize, out: &mut [f32]) {
        let mut chunk = [0i16; 64];
        for (i, o) in out.chunks_mut(64).enumerate() {
            let c = &mut chunk[..o.len()];
            self.read(start + 64 * i, c);
            for (d, &v) in o.iter_mut().zip(c.iter()) {
                *d = f32::from(v);
            }
        }
    }
}

impl Ft4Audio for &[i16] {
    fn len(&self) -> usize {
        <[i16]>::len(self)
    }
    fn read(&mut self, start: usize, out: &mut [i16]) {
        out.copy_from_slice(&self[start..start + out.len()]);
    }
    fn read_f32(&mut self, start: usize, out: &mut [f32]) {
        let n = out.len();
        for (d, &v) in out.iter_mut().zip(&self[start..start + n]) {
            *d = f32::from(v);
        }
    }
}

/// Four f32 at a 16-byte boundary: esp-dsp's PIE dot product (`dot_f32` with `dotprod-extern`) takes its vector path only for
/// operands aligned so (and a length that is a multiple of 4: a symbol, 576, is).
#[repr(C, align(16))]
#[derive(Clone, Copy, Default)]
struct Quad([f32; 4]);

/// The f32 a [`DftScratch`] holds: the four tones' `cos` and `sin` tables and one symbol, `NSPS` each (12 kHz, the larger rate; at
/// 8 kHz the first `9 x 384` are used).
pub const DFT_SCRATCH_F32: usize = 9 * NSPS;

enum Storage {
    Owned(Vec<Quad>),
    Borrowed(&'static mut [f32]),
}

/// The DFT's memory: the four tones' phasors at one carrier (`cos` and `sin` of `w_t n`, 576 each) and one symbol as f32,
/// [`DFT_SCRATCH_F32`] f32 (20.7 kB) at a 16-byte boundary. A worker keeps one, so a candidate allocates nothing. Where it lies
/// matters on a board: [`new`](Self::new) takes it from the heap (on an ESP32-S3, PSRAM: each table is over
/// `SPIRAM_MALLOC_ALWAYSINTERNAL`), [`in_buffer`](Self::in_buffer) uses the caller's (internal DRAM, say).
pub struct DftScratch {
    mem: Storage,
    carrier: f32,
    /// The rate the tables are for: their length (`nsps`) and their phase steps.
    rate: Ft4Rate,
    /// The refinement's coarse grid, made at the first refinement and kept: its phasors do not depend on the candidate. 3.6 KB.
    coarse: Option<alloc::boxed::Box<CoarseGrid>>,
}

/// The phasors of the refinement's coarse grid ([`refine_with`]): for each `w`, `exp(-j w)` and `exp(-j w start)` of the four Costas blocks,
/// and for each `beta`, `exp(j beta)`. The same `trig::cosf` / `trig::sinf` of the same arguments as made inside the search, so the search's
/// results are bit for bit the same; made once instead of for every candidate. On a Pico 2 W (single-precision FPU, `cosf` / `sinf` through
/// double precision in software) the refinement took 19.4 ms a candidate, 900 times the host's, almost all of it these 1 000 calls (2026-12-07).
struct CoarseGrid {
    w: [(f32, Complex<f32>, [Complex<f32>; 4]); (2 * COARSE_W + 1) as usize],
    beta: [(f32, Complex<f32>); (2 * COARSE_BETA + 1) as usize],
}

impl CoarseGrid {
    fn new() -> Self {
        Self {
            w: core::array::from_fn(|j| {
                let w = W_MAX * (j as i32 - COARSE_W) as f32 / COARSE_W as f32;
                (
                    w,
                    Complex::new(trig::cosf(-w), trig::sinf(-w)),
                    block_phasors(w),
                )
            }),
            beta: core::array::from_fn(|j| {
                let beta = W_MAX * (j as i32 - COARSE_BETA) as f32 / COARSE_BETA as f32;
                (beta, Complex::new(trig::cosf(beta), trig::sinf(beta)))
            }),
        }
    }
}

/// `exp(-j w start)` of the four Costas blocks' first symbols.
fn block_phasors(w: f32) -> [Complex<f32>; 4] {
    core::array::from_fn(|blk| {
        let ang = -w * COSTAS[blk].0 as f32;
        Complex::new(trig::cosf(ang), trig::sinf(ang))
    })
}

impl Default for DftScratch {
    fn default() -> Self {
        Self::new()
    }
}

impl DftScratch {
    pub fn new() -> Self {
        Self {
            mem: Storage::Owned(vec![Quad::default(); DFT_SCRATCH_F32 / 4]),
            carrier: f32::NAN,
            rate: Ft4Rate::Hz12000,
            coarse: None,
        }
    }

    /// The memory the caller gives: at least [`DFT_SCRATCH_F32`] f32, at a 16-byte boundary.
    ///
    /// # Panics
    /// If `buf` is shorter or not aligned so.
    pub fn in_buffer(buf: &'static mut [f32]) -> Self {
        assert!(
            buf.len() >= DFT_SCRATCH_F32,
            "DftScratch::in_buffer: {} f32, {} needed",
            buf.len(),
            DFT_SCRATCH_F32
        );
        assert_eq!(
            buf.as_ptr() as usize % 16,
            0,
            "DftScratch::in_buffer: not at a 16-byte boundary"
        );
        Self {
            mem: Storage::Borrowed(buf),
            carrier: f32::NAN,
            rate: Ft4Rate::Hz12000,
            coarse: None,
        }
    }

    fn all(&self) -> &[f32] {
        match &self.mem {
            // SAFETY: `Quad` is `repr(C)` four f32 with no padding: the Vec's storage is contiguous f32
            Storage::Owned(v) => unsafe {
                core::slice::from_raw_parts(v.as_ptr() as *const f32, v.len() * 4)
            },
            Storage::Borrowed(b) => b,
        }
    }

    fn all_mut(&mut self) -> &mut [f32] {
        match &mut self.mem {
            // SAFETY: as `all`, uniquely borrowed
            Storage::Owned(v) => unsafe {
                core::slice::from_raw_parts_mut(v.as_mut_ptr() as *mut f32, v.len() * 4)
            },
            Storage::Borrowed(b) => b,
        }
    }

    /// Table `i`: `cos` of tone `i` for `i < 4`, `sin` of tone `i - 4` for `i < 8`, the symbol at 8.
    fn part(&self, i: usize) -> &[f32] {
        let n = self.rate.nsps();
        &self.all()[i * n..(i + 1) * n]
    }

    /// The phasor tables of carrier `f` at `rate` (kept while they are the ones they hold).
    fn tables(&mut self, f: f32, rate: Ft4Rate) {
        if self.carrier == f && self.rate == rate {
            return;
        }
        let n = rate.nsps();
        let all = self.all_mut();
        for t in 0..4 {
            let w = tone_w(f, t, rate);
            let step = Complex::new(trig::cosf(w), trig::sinf(w));
            let mut ph = Complex::new(1.0f32, 0.0);
            for i in 0..n {
                all[t * n + i] = ph.re;
                all[(4 + t) * n + i] = ph.im;
                ph *= step;
            }
        }
        self.carrier = f;
        self.rate = rate;
    }

    /// The symbol at `start` read from `audio` and loaded as f32; `false` (nothing loaded) if it is off the slot.
    fn load_from<A: Ft4Audio + ?Sized>(&mut self, audio: &mut A, start: i64) -> bool {
        let n = self.rate.nsps();
        if start < 0 || start as usize + n > audio.len() {
            return false;
        }
        audio.read_f32(start as usize, &mut self.all_mut()[8 * n..9 * n]);
        true
    }

    /// The loaded symbol's DFT at tone `t` of the tables' carrier: `sum x[n] exp(j w_t n)`.
    fn tone(&self, t: usize) -> Complex<f32> {
        use crate::engine::dsp::dotprod::dot_f32;
        let x = self.part(8);
        Complex::new(dot_f32(x, self.part(t)), dot_f32(x, self.part(4 + t)))
    }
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
    DftScratch::new().refine(audio, cand)
}

impl DftScratch {
    /// [`refine`] in this memory (no allocation).
    pub fn refine(&mut self, mut audio: &[i16], cand: &Ft4CellsCand) -> (i64, f32, f32) {
        refine_with(self, &mut audio, cand)
    }

    /// [`direct_cs`] in this memory (the tables reused while the carrier is the same).
    pub fn direct_cs(&mut self, mut audio: &[i16], s0: i64, f: f32) -> Vec<Complex<f32>> {
        direct_cs_with(self, &mut audio, s0, f, Ft4Rate::Hz12000)
    }
}

fn refine_with<A: Ft4Audio + ?Sized>(
    sc_: &mut DftScratch,
    audio: &mut A,
    cand: &Ft4CellsCand,
) -> (i64, f32, f32) {
    let (sc, fc) = (cand.start_sample(), cand.freq_hz());
    let rate = cand.rate();
    let nsps = rate.nsps();
    sc_.tables(fc, rate);
    // the sync symbols' values, `v[block][i]` at tone `COSTAS[block].1[i]`; a symbol outside the audio stays zero
    let mut v = [[Complex::new(0.0f32, 0.0); 4]; 4];
    let mut total = 0.0f32;
    for (blk, (start, pat)) in COSTAS.iter().enumerate() {
        for (i, &tone) in pat.iter().enumerate() {
            let st = sc + ((start + i) * nsps) as i64;
            if !sc_.load_from(audio, st) {
                continue;
            }
            let z = carrier_phase(fc, st, rate) * sc_.tone(tone);
            total += z.norm_sqr();
            v[blk][i] = z;
        }
    }
    // `|sum_k v_k exp(-j (w k - beta t_k))|^2`, separated: for a `w`, the four tones' sums `a_t = sum_{k: t_k = t} v_k exp(-j w k)`
    // (five sin / cos: the four blocks' first symbols and one step), then for a `beta` `|sum_t a_t exp(j beta t)|^2`
    let per_tone_at = |step: Complex<f32>, starts: &[Complex<f32>; 4]| -> [Complex<f32>; 4] {
        let mut a = [Complex::new(0.0f32, 0.0); 4];
        for (blk, (_, pat)) in COSTAS.iter().enumerate() {
            let mut ph = starts[blk];
            for (i, &tone) in pat.iter().enumerate() {
                a[tone] += v[blk][i] * ph;
                ph *= step;
            }
        }
        a
    };
    let per_tone = |w: f32| {
        per_tone_at(
            Complex::new(trig::cosf(-w), trig::sinf(-w)),
            &block_phasors(w),
        )
    };
    // `exp(j beta)` is made once a `beta` (the coarse ones here, the fine ones below), not once a `(w, beta)`
    let over_beta = |a: &[Complex<f32>; 4], e: Complex<f32>| -> f32 {
        let (mut ph, mut sum) = (Complex::new(1.0f32, 0.0), Complex::new(0.0f32, 0.0));
        for at in a {
            sum += at * ph;
            ph *= e;
        }
        sum.norm_sqr()
    };
    let phasor = |b: f32| Complex::new(trig::cosf(b), trig::sinf(b));
    let grid = sc_
        .coarse
        .get_or_insert_with(|| alloc::boxed::Box::new(CoarseGrid::new()));
    let mut best = (f32::MIN, 0.0f32, 0.0f32);
    for &(w, step, ref starts) in &grid.w {
        let a = per_tone_at(step, starts);
        for &(beta, e) in &grid.beta {
            let p = over_beta(&a, e);
            if p > best.0 {
                best = (p, w, beta);
            }
        }
    }
    let (w0, b0) = (best.1, best.2);
    let fine: [(f32, Complex<f32>); (2 * FINE + 1) as usize] = core::array::from_fn(|j| {
        let beta = b0 + FINE_BETA_STEP * (j as i32 - FINE) as f32;
        (beta, phasor(beta))
    });
    for i in -FINE..=FINE {
        let w = w0 + FINE_W_STEP * i as f32;
        let a = per_tone(w);
        for &(beta, e) in &fine {
            let p = over_beta(&a, e);
            if p > best.0 {
                best = (p, w, beta);
            }
        }
    }
    let df_off = best.1 * rate.hz() as f32 / (core::f32::consts::TAU * nsps as f32);
    let tau = best.2 * nsps as f32 / core::f32::consts::TAU;
    let coherence = best.0 / (16.0 * total).max(1e-12);
    (sc + tau.round() as i64, fc + df_off, coherence)
}

/// `exp(-j 2 pi f start / fs)`: the carrier taken off against the slot's sample index, the phase reduced to a turn before it reaches f32
/// (`f * start` runs to millions of cycles).
fn carrier_phase(f: f32, start: i64, rate: Ft4Rate) -> Complex<f32> {
    let turns = (f64::from(f) * start as f64 / f64::from(rate.hz())).fract();
    let a = -core::f32::consts::TAU * turns as f32;
    Complex::new(trig::cosf(a), trig::sinf(a))
}

/// The symbol spectra of the frame at start `s0` and carrier `f`, `/1000`-scaled as `symbol_spectra`'s: for each of the 103
/// symbols the DFT at the four tones, with the baseband path's phase reference (the carrier taken off against the slot's sample
/// index, the tones against the index in the symbol), so that the coherent LLR rungs see what they see on a baseband. A symbol
/// outside the audio is zero. The DFT is two dot products a tone and symbol against phasor tables made once for the carrier.
pub fn direct_cs(mut audio: &[i16], s0: i64, f: f32) -> Vec<Complex<f32>> {
    direct_cs_with(&mut DftScratch::new(), &mut audio, s0, f, Ft4Rate::Hz12000)
}

fn direct_cs_with<A: Ft4Audio + ?Sized>(
    sc_: &mut DftScratch,
    audio: &mut A,
    s0: i64,
    f: f32,
    rate: Ft4Rate,
) -> Vec<Complex<f32>> {
    let n_sym = <Ft4 as FrameLayout>::N_SYMBOLS as usize;
    let ntones = <Ft4 as ModulationParams>::NTONES as usize;
    let mut cs = vec![Complex::new(0.0f32, 0.0); n_sym * ntones];
    sc_.tables(f, rate);
    for k in 0..n_sym {
        let start = s0 + (k * rate.nsps()) as i64;
        if !sc_.load_from(audio, start) {
            continue;
        }
        let carrier = carrier_phase(f, start, rate);
        for t in 0..ntones {
            cs[k * ntones + t] = carrier * sc_.tone(t) / 1000.0;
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

/// The decode of one candidate at a time: the options and the DFT's memory ([`DftScratch`]), nothing else kept between candidates.
pub struct Ft4CellsWorker {
    opts: Ft4CellsOptions,
    dft: DftScratch,
    /// The a-priori hypotheses, `(mask, values, pass id)` over the codeword ([`set_ap`](Self::set_ap)); none by default.
    ap: Vec<(Vec<u8>, Vec<u8>, u8)>,
}

impl Ft4CellsWorker {
    pub fn new(opts: &Ft4CellsOptions) -> Self {
        Self::with_scratch(opts, DftScratch::new())
    }

    /// A worker on the caller's DFT memory ([`DftScratch::in_buffer`]).
    pub fn with_scratch(opts: &Ft4CellsOptions, dft: DftScratch) -> Self {
        Self {
            opts: *opts,
            dft,
            ap: Vec::new(),
        }
    }

    /// The a-priori hypotheses the ladder's last rung tries on a candidate the blind rungs failed: the list `ft4_decode.f90` builds
    /// for a receiver (`iaptype` 1, the blind `CQ ??? ???`, always; with a hint, `iaptype` 2, `MyCall ??? ???`, and the hint's own),
    /// `msg::decode_request::wsjt_ap_list`'s. `None`: the blind CQ alone. Call [`clear_ap`](Self::clear_ap) for none (the default).
    pub fn set_ap(&mut self, hint: Option<&crate::msg::ApHint>) {
        self.ap = crate::msg::decode_request::wsjt_ap_list::<Ft4>(hint);
    }

    /// No a-priori hypothesis (the default).
    pub fn clear_ap(&mut self) {
        self.ap.clear();
    }

    /// Refine `cand` on the slot's `audio` (sample 0 = the slot's start), take its symbol spectra, and run the decoder's ladder if
    /// `nsync > opts.nsync_gate`. The result's `freq_hz` is the refined carrier, `dt_sec` the refined start less the FT4 offset, and
    /// `snr_db` WSJT-X's (`ft4_decode.f90`: from `getcandidates4.f90`'s score, read off `snr` at the refined carrier); `NaN` without
    /// a profile. `sync_score` is the refinement's coherence (0..1: the power of the 16
    /// sync symbols coherently summed at the refined offsets, over 16 times their total), not the faithful path's coherent sync score.
    pub fn decode_candidate(
        &mut self,
        mut audio: &[i16],
        cand: &Ft4CellsCand,
        snr: Option<&Ft4SnrProfile>,
    ) -> Option<DecodeResult> {
        self.decode_candidate_from(&mut audio, cand, snr)
    }

    /// [`decode_candidate`](Self::decode_candidate) reading the slot through `audio` a symbol at a time (the slot outside the decoder's
    /// memory), at the candidate's rate ([`Ft4CellsCand::rate`]: its store's). The same result as the slice for the same samples.
    pub fn decode_candidate_from<A: Ft4Audio + ?Sized>(
        &mut self,
        audio: &mut A,
        cand: &Ft4CellsCand,
        snr: Option<&Ft4SnrProfile>,
    ) -> Option<DecodeResult> {
        let rate = cand.rate();
        let (s0, f, energy) = refine_with(&mut self.dft, audio, cand);
        let cs = direct_cs_with(&mut self.dft, audio, s0, f, rate);
        let nsync = sync_quality::<Ft4>(&cs);
        if nsync <= self.opts.nsync_gate {
            return None;
        }
        let refined = SyncCandidate {
            freq_hz: f,
            dt_sec: s0 as f32 / rate.hz() as f32 - <Ft4 as FrameLayout>::TX_START_OFFSET_S,
            score: energy,
        };
        let ap: Vec<(&[u8], &[u8], u8)> = self
            .ap
            .iter()
            .map(|(m, v, p)| (&m[..], &v[..], *p))
            .collect();
        let ctx = LadderCtx {
            depth: self.opts.depth,
            strictness: DecodeStrictness::Normal,
            // no earlier decodes: the OSD's skip of a candidate within 20 Hz of one is a multi-pass rule, and this is one pass
            known: &[],
            cand_freq_hz: f,
            ap: &ap,
            skip_snr: false,
            skip_llr_nsym_max: false,
            accept: &AcceptAll,
            soft: None,
            qso: QsoFreq::Unknown,
            nsync,
            bp_max_iter: BP_MAX_ITER,
            refined: &refined,
            sync_cv: sync_power_cv(&sync_block_power(&cs)),
        };
        let snr_db = snr.map_or(f32::NAN, |p| ft4_snr_db(p.score_at(f)));
        let r = decode_cs_ladder::<Ft4, AcceptAll, _>(&cs, &ctx, |_, _| snr_db)?;
        // a decode whose 77 bits do not unpack is dropped, as `ft4_decode.f90:447-448` does (`if(.not.unpk77_success) exit`): with
        // the blind CQ hypothesis, 1 000 noise-only slots gave one such, CRC good, 24 hard errors (`tests/ft4_cells.rs`)
        // `unpack77_ok` is `unpack77_fields(.., no table).is_some()`, which is `unpack77`'s success, rendering nothing (no text
        // in an image that renders none: `docs/notes/ICAP_FIT.md`)
        if self.opts.unpack_check && !crate::msg::wsjt77::unpack77_ok(r.message77()) {
            return None;
        }
        Some(r)
    }
}
