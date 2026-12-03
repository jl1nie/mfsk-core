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
    /// The ladder's depth (BP and OSD).
    pub depth: DecodeDepth,
    /// Drop a decode whose 77 bits do not unpack (`ft4_decode.f90:447-448`). On: noise-only slots decode nothing whatever
    /// the gate (1 000 slots, gates 2 to 11); off, the gate is all that stops them (gate 8 gives phantoms). For the guard test.
    #[doc(hidden)]
    pub unpack_check: bool,
}

impl Ft4CellsOptions {
    /// Profile P0 (CoreS3): 30 candidates, `nsync > 10` (was 11: 2026-11-30, `docs/notes/FT4_CELLS_DESIGN.md` section 21), the refinement from the sync symbols' phases (`FT4_CELLS_DESIGN.md` sections
    /// 7, 8, 11: on the host, no phantom in 10 000 noise-only slots, more decodes than the baseband path at the same candidate count).
    pub const fn p0() -> Self {
        Self {
            max_cand: 30,
            nsync_gate: 10,
            depth: DecodeDepth::FULL,
            unpack_check: true,
        }
    }
}

impl Ft4CellsOptions {
    /// The preset for audio at `rate`: [`p0`](Self::p0) at 12 kHz; at 8 kHz the same with `nsync > 11`. Measured on 10 000
    /// noise-only slots at 8 kHz (`docs/notes/ICAP_FIT.md`): `> 10` let 1 plain and 4 own-call AP phantoms through (12 kHz: 0 and 1),
    /// `> 11` 0 and 2; the WSJT-X recording resampled to 8 kHz decodes 13 at both.
    pub const fn p0_for(rate: super::Ft4Rate) -> Self {
        match rate {
            super::Ft4Rate::Hz8000 => Self {
                nsync_gate: 11,
                ..Self::p0()
            },
            _ => Self::p0(),
        }
    }
}

impl Default for Ft4CellsOptions {
    fn default() -> Self {
        Self::p0()
    }
}
