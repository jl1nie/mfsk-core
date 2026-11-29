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
    subtract_fixed_stage, subtract_stage,
};
pub use worker::{DFT_SCRATCH_F32, DftScratch, Ft4CellsWorker, direct_cs, refine};

use crate::engine::frame::DecodeResult;
use crate::engine::ft4_coarse::{Ft4SavgBuilder, Ft4SnrProfile};

/// The SNR profile of a whole slot (`getcandidates4.f90`'s smoothed, baseline-divided spectrum over the coarse search's 100-3 000
/// Hz): what a decode's SNR is read from. A board builds the periodogram during capture ([`Ft4SavgBuilder::push`]).
pub fn snr_profile(audio: &[i16]) -> Option<Ft4SnrProfile> {
    let mut b = Ft4SavgBuilder::new(audio.len());
    b.push(audio);
    Ft4SnrProfile::new(&b.finish(), 100.0, 3000.0)
}

/// Audio rate the flow reads, Hz.
pub const SAMPLE_RATE_HZ: u32 = 12_000;
/// Samples a symbol (FT4: 20.833 Hz tone spacing at 12 kHz).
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
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
    let mut producer = Ft4CellsProducer::new(audio.len(), ft4_gain_shift_for_peak(peak));
    producer.finish(audio);
    let cands = search(producer.store(), opts.max_cand);
    let snr = snr_profile(audio);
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
