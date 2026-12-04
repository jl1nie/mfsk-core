// SPDX-License-Identifier: GPL-3.0-only
//! FT4 on half-dB cells: the search on a store of row spectra made while the slot is captured, the symbol spectra of each
//! candidate by a direct DFT of the audio, then the decoder's own ladder (`docs/notes/FT4_CELLS_DESIGN.md`).
//!
//! **A divergence from WSJT-X, an option for profile P0** (`docs/notes/PROFILES.md`; Issue #766). `ft4_decode.f90` finds its
//! candidates by `getcandidates4` (a whole-slot averaged spectrum), then for each one downsamples (`ft4_downsample`), searches
//! `Δt` and frequency (`sync4d`) and takes the symbol spectra from that baseband. This flow replaces the first three: the
//! carrier and the start come from a 2-D search over the cells (the four Costas blocks scored on 0.5 dB rows, a row every half
//! symbol), are refined by a direct DFT of the 16 sync symbols, and the 103 symbols' spectra are a direct DFT of the audio at
//! the refined start and carrier, with the baseband path's phase reference. What it does after that is the decoder's
//! ([`decode_cs_ladder`](crate::engine::pipeline::decode_cs_ladder): LLR staircase, BP, OSD), unchanged. It exists because on
//! a CoreS3 the DDC and the `Δt` search are 130 of a candidate's 150 ms, and that budget holds about 12 candidates.
//!
//! One gate of its own: a candidate goes into the ladder only at `nsync > 11` (the faithful path's is `> 8`): the search returns
//! its best positions whatever their score, and at `> 8` noise-only slots decoded 3-4 phantoms in 1 000 (design note section 7).
//!
//! The parts, as the FT8 cells flow has them: [`Ft4Cells`] (the store), [`Ft4CellsProducer`] (its rows a block of audio at a
//! time), [`search`] (the candidates), [`Ft4CellsWorker`] (one candidate's decode), [`Ft4CellsOptions`] (the preset) and
//! [`decode_slot`] (all of it on a whole slot).

mod options;
mod producer;
mod search;
mod store;
mod subtract;
mod worker;

use alloc::vec::Vec;

pub use options::Ft4CellsOptions;
pub use producer::{Ft4CellsProducer, ft4_gain_shift_for_peak};
pub use search::{Ft4CellsCand, score_every_position, search, search_all_positions};
pub use store::Ft4Cells;
pub use subtract::{
    FixedTables, GfskPulse, subtract_cheap, subtract_cheap_blocks, subtract_fixed_blocks,
    subtract_fixed_stage, subtract_stage, subtract_symbols_linear, subtract_symbols_linear_refined,
};
pub use worker::{DFT_SCRATCH_F32, DftScratch, Ft4Audio, Ft4CellsWorker, direct_cs, refine};

use crate::engine::frame::DecodeResult;
use crate::engine::ft4_coarse::{Ft4SavgBuilder, Ft4SnrProfile};

/// The SNR profile of a whole slot of 12 kHz audio (`getcandidates4.f90`'s smoothed, baseline-divided spectrum over the coarse
/// search's 100-3 000 Hz): what a decode's SNR is read from. A board builds the periodogram during capture ([`Ft4SavgBuilder::push`]).
pub fn snr_profile(audio: &[i16]) -> Option<Ft4SnrProfile> {
    snr_profile_at(audio, Ft4Rate::Hz12000)
}

/// [`snr_profile`] of audio at `rate` (at 8 kHz the same 5.208 Hz bins, [`Ft4SavgBuilder::with_nsps`]). A receiver that has the audio a
/// block at a time feeds `Ft4SavgBuilder::with_nsps(rate.nsps(), slot_samples)` as it arrives instead.
pub fn snr_profile_at(audio: &[i16], rate: Ft4Rate) -> Option<Ft4SnrProfile> {
    let mut b = Ft4SavgBuilder::with_nsps(rate.nsps(), audio.len());
    b.push(audio);
    Ft4SnrProfile::new(&b.finish(), 100.0, 3000.0)
}

/// The audio rate the flow reads. The store's grid is the same at both: a row every half symbol (24 ms), bins of 10.4167 Hz (one
/// symbol zero-padded to two), so the store, the search and the candidates' rows do not depend on it; the producer's transform
/// (1 152 or 768 points), the worker's DFT (576 or 384 samples a symbol) and the SNR periodogram do.
///
/// `Hz8000` is a divergence from WSJT-X (which reads 12 kHz only), for a receiver whose audio is 8 kHz (ICAP's radios:
/// `docs/notes/ICAP_FIT.md`): FT4's four tones span 83 Hz above a carrier of at most 3 000 Hz, inside 4 kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[non_exhaustive]
pub enum Ft4Rate {
    /// 12 000 Hz: `NSPS` 576, row transform 1 152 points. What [`decode_slot`] and the constants of this module are.
    #[default]
    Hz12000,
    /// 8 000 Hz: `NSPS` 384, row transform 768 points.
    Hz8000,
}

impl Ft4Rate {
    /// The rate for `hz`, if there is one: `12_000` and `8_000`.
    pub const fn from_hz(hz: u32) -> Option<Self> {
        match hz {
            12_000 => Some(Ft4Rate::Hz12000),
            8_000 => Some(Ft4Rate::Hz8000),
            _ => None,
        }
    }

    /// The rate, Hz.
    pub const fn hz(self) -> u32 {
        match self {
            Ft4Rate::Hz12000 => 12_000,
            Ft4Rate::Hz8000 => 8_000,
        }
    }

    /// Samples a symbol (48 ms).
    pub const fn nsps(self) -> usize {
        self.hz() as usize * 6 / 125
    }

    /// The row transform: one symbol zero-padded to twice its length.
    pub const fn nfft(self) -> usize {
        2 * self.nsps()
    }

    /// Samples between rows (half a symbol).
    pub const fn hop(self) -> usize {
        self.nsps() / 2
    }
}

// the 12 kHz rate is this module's constants, and the grid is the same at 8 kHz (a bin of `hz / nfft`, a row of `hop / hz`)
const _: () = {
    assert!(
        Ft4Rate::Hz12000.nsps() == NSPS
            && Ft4Rate::Hz12000.nfft() == NFFT
            && Ft4Rate::Hz12000.hop() == HOP
    );
    assert!(Ft4Rate::Hz12000.hz() == SAMPLE_RATE_HZ);
    assert!(
        Ft4Rate::Hz8000.nsps() == 384
            && Ft4Rate::Hz8000.nfft() == 768
            && Ft4Rate::Hz8000.hop() == 192
    );
    assert!(
        Ft4Rate::Hz8000.hz() as usize * NFFT == SAMPLE_RATE_HZ as usize * Ft4Rate::Hz8000.nfft()
    );
    assert!(Ft4Rate::Hz8000.hop() * SAMPLE_RATE_HZ as usize == HOP * Ft4Rate::Hz8000.hz() as usize);
};

/// Audio rate the flow reads at [`Ft4Rate::Hz12000`], Hz.
pub const SAMPLE_RATE_HZ: u32 = 12_000;
/// Samples a symbol at 12 kHz (FT4: 20.833 Hz tone spacing).
pub const NSPS: usize = 576;
/// The row transform: one symbol zero-padded to twice its length, so a bin is half the tone spacing.
pub const NFFT: usize = 2 * NSPS;
/// Samples between rows: two rows a symbol.
pub const HOP: usize = NSPS / 2;
/// Rows a symbol.
pub const ROWS_PER_SYMBOL: usize = NSPS / HOP;
/// Width of a bin, Hz (10.4167).
pub const BIN_HZ: f32 = SAMPLE_RATE_HZ as f32 / NFFT as f32;
/// Bins between two tones.
pub const TONE_BINS: usize = NFFT / NSPS;
/// The lowest and the highest carrier (tone 0) the search tries, as bins: 100 and 3 000 Hz, the band of the baseband path's
/// coarse search.
pub const CARRIER_BIN_MIN: usize = 10;
pub const CARRIER_BIN_MAX: usize = 288;
/// Bins of the store's row: the carriers and the three tones above the highest one.
pub const ROW_BINS: usize = CARRIER_BIN_MAX + 3 * TONE_BINS - CARRIER_BIN_MIN + 1;

/// Decode a whole slot of 12 kHz audio (slot start at sample 0): the store made in one go, the search, each candidate through
/// the worker in score order, one decode per message (the first, which is the better-scored candidate). What a caller with the
/// whole slot at hand runs (the host, the tests); a board makes the store on the way ([`Ft4CellsProducer::advance`]) and deals
/// the candidates out itself, with the periodogram for the SNR built during capture as well.
pub fn decode_slot(audio: &[i16], opts: &Ft4CellsOptions) -> Vec<DecodeResult> {
    decode_slot_at(audio, Ft4Rate::Hz12000, opts)
}

/// [`decode_slot`] of audio at `rate`. At 12 kHz it is `decode_slot`, bit for bit.
pub fn decode_slot_at(audio: &[i16], rate: Ft4Rate, opts: &Ft4CellsOptions) -> Vec<DecodeResult> {
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
    let mut producer = Ft4CellsProducer::new_at(rate, audio.len(), ft4_gain_shift_for_peak(peak));
    producer.finish(audio);
    let cands = search(producer.store(), opts.max_cand);
    let snr = snr_profile_at(audio, rate);
    let mut worker = Ft4CellsWorker::new(opts);
    let mut out: Vec<DecodeResult> = Vec::new();
    for c in &cands {
        if let Some(r) = worker.decode_candidate(audio, c, snr.as_ref())
            && !out.iter().any(|o| o.info == r.info)
        {
            out.push(r);
        }
    }
    out
}
