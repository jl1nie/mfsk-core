// SPDX-License-Identifier: GPL-3.0-only
//! The flow's knobs and the measured preset.

use crate::engine::frame::DecodeDepth;

/// What the FT4 cells flow is run with. [`p0`](Self::p0) is the preset the measurements were made with; the fields are public
/// for the experiments that move one of them.
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub struct Ft4CellsOptions {
    /// Candidates taken from the search.
    pub max_cand: usize,
    /// A candidate goes into the ladder only at `nsync > nsync_gate` (16 sync symbols; the faithful path's gate is 8).
    pub nsync_gate: u32,
    /// The refinement's starts: every `ref_step` samples within half a row of the cells' start.
    pub ref_step: i64,
    /// The refinement's carriers: the cells' carrier and `ref_carriers` either side, 2.6 Hz apart.
    pub ref_carriers: i32,
    /// The ladder's depth (BP and OSD).
    pub depth: DecodeDepth,
}

impl Ft4CellsOptions {
    /// Profile P0 (CoreS3): 30 candidates, `nsync > 11`, 3 starts x 3 carriers (`FT4_CELLS_DESIGN.md` sections 2, 7, 8: on the
    /// host, no phantom in 10 000 noise-only slots, +8-18 % decodes against the baseband path at the candidates the board affords).
    pub const fn p0() -> Self {
        Self {
            max_cand: 30,
            nsync_gate: 11,
            ref_step: 144,
            ref_carriers: 1,
            depth: DecodeDepth::FULL,
        }
    }
}

impl Default for Ft4CellsOptions {
    fn default() -> Self {
        Self::p0()
    }
}
