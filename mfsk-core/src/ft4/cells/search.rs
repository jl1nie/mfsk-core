// SPDX-License-Identifier: GPL-3.0-only
//! The candidates: a 2-D search of the cells (carrier x start row) for the four Costas blocks.

use alloc::vec::Vec;

use super::store::Ft4Cells;
use super::{CARRIER_BIN_MAX, CARRIER_BIN_MIN, HOP, ROWS_PER_SYMBOL, TONE_BINS};

/// The four sync blocks, `(first symbol, tones)`: `FT4_SYNC_BLOCKS` (WSJT-X `genft4.f90`'s `icos4a..d`).
pub(super) const COSTAS: [(usize, [usize; 4]); 4] = [
    (0, [0, 1, 3, 2]),
    (33, [1, 0, 2, 3]),
    (66, [2, 3, 1, 0]),
    (99, [3, 2, 0, 1]),
];

/// Start rows searched: symbol 0's frame starts `r0 * HOP` samples into the slot, from -1 152 to 20 160 samples (-0.10 .. 1.68 s,
/// `DT` -0.60 .. +1.18; the probe's range, `ft4_cells_probe.rs`).
const R0_MIN: i64 = -1152 / HOP as i64;
const R0_MAX: i64 = 20_160 / HOP as i64;

/// A position kept only if no better one is within this many bins and rows.
const SUPPRESS_BINS: i64 = 3;
const SUPPRESS_ROWS: i64 = 8;

/// One candidate: the carrier (tone 0) as an absolute bin, the row of symbol 0's frame, the score (the sum over the 16 sync symbols
/// of four times the sync tone's cell minus the four tones' cells, in 0.5 dB units).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct Ft4CellsCand {
    pub carrier_bin: usize,
    pub row0: i64,
    pub score: i32,
}

impl Ft4CellsCand {
    /// A candidate made by hand (a board bench replaying the host's search, a test).
    pub const fn new(carrier_bin: usize, row0: i64, score: i32) -> Self {
        Self {
            carrier_bin,
            row0,
            score,
        }
    }

    /// The carrier, Hz.
    pub fn freq_hz(&self) -> f32 {
        self.carrier_bin as f32 * super::BIN_HZ
    }

    /// The sample where symbol 0 starts.
    pub fn start_sample(&self) -> i64 {
        self.row0 * HOP as i64
    }

    /// The last row the candidate's score reads, plus one: the candidate can be decoded early once the store has this many rows.
    pub fn rows_needed(&self) -> i64 {
        self.row0 + (ROWS_PER_SYMBOL * (COSTAS[3].0 + 3)) as i64 + 1
    }

    /// Whether a store with `filled` rows holds every row its score reads.
    pub fn ready(&self, filled: usize) -> bool {
        self.rows_needed() <= filled as i64
    }
}

fn score_at(cells: &Ft4Cells, b: usize, r0: i64) -> i32 {
    let first = cells.first_bin();
    let mut s = 0i32;
    for (start, pat) in COSTAS {
        for (i, &tone) in pat.iter().enumerate() {
            let r = r0 + (ROWS_PER_SYMBOL * (start + i)) as i64;
            let Some(row) = (r >= 0).then(|| cells.row(r as usize)).flatten() else {
                continue;
            };
            let at = |t: usize| i32::from(row[b - first + TONE_BINS * t]);
            s += 4 * at(tone) - (at(0) + at(1) + at(2) + at(3));
        }
    }
    s
}

/// The best `n` positions of the filled rows, best first, each at least [`SUPPRESS_BINS`] bins or [`SUPPRESS_ROWS`] rows from a
/// better one. Rows not yet filled are left out of a score (a store still growing gives the score so far).
pub fn search(cells: &Ft4Cells, n: usize) -> Vec<Ft4CellsCand> {
    let mut all: Vec<Ft4CellsCand> = Vec::new();
    for b in CARRIER_BIN_MIN..=CARRIER_BIN_MAX {
        for r0 in R0_MIN..=R0_MAX {
            all.push(Ft4CellsCand {
                carrier_bin: b,
                row0: r0,
                score: score_at(cells, b, r0),
            });
        }
    }
    // stable: equal scores keep the order of the loops above (carrier, then row)
    all.sort_by(|a, b| b.score.cmp(&a.score));
    let mut out: Vec<Ft4CellsCand> = Vec::with_capacity(n);
    for c in all {
        if out.len() == n {
            break;
        }
        if out.iter().all(|o| {
            (o.carrier_bin as i64 - c.carrier_bin as i64).abs() > SUPPRESS_BINS
                || (o.row0 - c.row0).abs() > SUPPRESS_ROWS
        }) {
            out.push(c);
        }
    }
    out
}
