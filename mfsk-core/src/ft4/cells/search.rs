// SPDX-License-Identifier: GPL-3.0-only
//! The candidates: a 2-D search of the cells (carrier x start row) for the four Costas blocks.

use alloc::vec::Vec;

use super::store::Ft4Cells;
use super::{CARRIER_BIN_MAX, CARRIER_BIN_MIN, Ft4Rate, HOP, ROWS_PER_SYMBOL, TONE_BINS};

/// The four sync blocks, `(first symbol, tones)`: `FT4_SYNC_BLOCKS` (WSJT-X `genft4.f90`'s `icos4a..d`).
pub(super) const COSTAS: [(usize, [usize; 4]); 4] = [
    (0, [0, 1, 3, 2]),
    (33, [1, 0, 2, 3]),
    (66, [2, 3, 1, 0]),
    (99, [3, 2, 0, 1]),
];

/// Start rows searched: symbol 0's frame starts `r0 * HOP` samples into the slot, from -1 152 to 20 160 samples (-0.10 .. 1.68 s,
/// `DT` -0.60 .. +1.18; the probe's range, `ft4_cells_probe.rs`). Rows of 24 ms at either rate, so the same rows at 8 kHz.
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
    /// The rate of the store it was found in: where its rows are in samples.
    rate: Ft4Rate,
}

impl Ft4CellsCand {
    /// A candidate made by hand (a board bench replaying the host's search, a test), of a 12 kHz store.
    pub const fn new(carrier_bin: usize, row0: i64, score: i32) -> Self {
        Self {
            carrier_bin,
            row0,
            score,
            rate: Ft4Rate::Hz12000,
        }
    }

    /// The candidate as one of a store at `rate` (the same carrier and row; its samples at that rate).
    pub const fn at_rate(self, rate: Ft4Rate) -> Self {
        Self { rate, ..self }
    }

    /// The audio rate of its store.
    pub const fn rate(&self) -> Ft4Rate {
        self.rate
    }

    /// The carrier, Hz.
    pub fn freq_hz(&self) -> f32 {
        self.carrier_bin as f32 * super::BIN_HZ
    }

    /// The sample where symbol 0 starts.
    pub fn start_sample(&self) -> i64 {
        self.row0 * self.rate.hop() as i64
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

/// Positions kept for the selection, per candidate asked for (FT8's cells search keeps the same factor, `RAW_FACTOR`): a station's
/// neighbourhood scores high around its peak and is suppressed, so more positions than candidates are needed.
const KEEP_FACTOR: usize = 12;

/// The best `n` positions of the filled rows, best first, each at least [`SUPPRESS_BINS`] bins or [`SUPPRESS_ROWS`] rows from a
/// better one. Rows not yet filled are left out of a score (a store still growing gives the score so far).
///
/// Ordered by score, then by the scan's order (carrier, then row). Only the best `KEEP_FACTOR x n` positions are held (8.6 kB for 30,
/// not the 0.5 MB of every position); the selection over them is the selection over all of them whenever it fills `n` before it
/// runs out, and when it runs out it is made again over four times as many, up to all.
pub fn search(cells: &Ft4Cells, n: usize) -> Vec<Ft4CellsCand> {
    let total = (CARRIER_BIN_MAX - CARRIER_BIN_MIN + 1) * (R0_MAX - R0_MIN + 1) as usize;
    let mut keep = (KEEP_FACTOR * n).max(1);
    loop {
        let top = best_positions(cells, keep);
        let out = select(&top, n);
        if out.len() == n || top.len() == total || keep >= total {
            return out;
        }
        keep = (keep * 4).min(total);
    }
}

/// The `keep` best positions, best first (score descending, then scan order).
fn best_positions(cells: &Ft4Cells, keep: usize) -> Vec<Ft4CellsCand> {
    use alloc::collections::BinaryHeap;
    use core::cmp::Reverse;
    // the heap's top is the worst kept: the lowest score, and among equal scores the latest in the scan
    let mut heap: BinaryHeap<(Reverse<i32>, u32)> = BinaryHeap::with_capacity(keep + 1);
    let rows_n = (R0_MAX - R0_MIN + 1) as u32;
    // rows outer, carriers inner: a start row's 16 sync rows are read along their bytes, not hopped between for each carrier (the store
    // is in PSRAM on a board). The key's `order` is the carrier-then-row scan's whichever way the loops run, and a bounded heap on a
    // total order keeps the same set whatever order it is fed in
    for r0 in R0_MIN..=R0_MAX {
        for b in CARRIER_BIN_MIN..=CARRIER_BIN_MAX {
            let order = (b - CARRIER_BIN_MIN) as u32 * rows_n + (r0 - R0_MIN) as u32;
            let s = score_at(cells, b, r0);
            if heap.len() < keep {
                heap.push((Reverse(s), order));
            } else if let Some(&(Reverse(worst), worst_order)) = heap.peek()
                && (s > worst || (s == worst && order < worst_order))
            {
                heap.pop();
                heap.push((Reverse(s), order));
            }
        }
    }
    let rows = (R0_MAX - R0_MIN + 1) as u32;
    // score descending, then scan order (carrier, then row): what the full sort's stability gave. The heap's key is that order
    // reversed and total (`order` is distinct per position), so its pops, worst first, written from the back are the sorted
    // list: no `sort_by` (its merge-sort, 436 bytes of the armv7a FT4 image, `docs/notes/ICAP_FIT.md`).
    let blank = Ft4CellsCand {
        carrier_bin: 0,
        row0: 0,
        score: 0,
        rate: cells.rate(),
    };
    let mut v: Vec<Ft4CellsCand> = alloc::vec![blank; heap.len()];
    for slot in v.iter_mut().rev() {
        if let Some((Reverse(score), o)) = heap.pop() {
            *slot = Ft4CellsCand {
                carrier_bin: CARRIER_BIN_MIN + (o / rows) as usize,
                row0: R0_MIN + (o % rows) as i64,
                score,
                rate: cells.rate(),
            };
        }
    }
    v
}

/// The greedy selection: in order, a position not within the suppression distance of one already taken, until `n`.
fn select(sorted: &[Ft4CellsCand], n: usize) -> Vec<Ft4CellsCand> {
    let mut out: Vec<Ft4CellsCand> = Vec::with_capacity(n);
    for &c in sorted {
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

/// The search over every position, held and sorted (what [`search`] was before it kept a top `n`): the reference its tests compare it to.
#[doc(hidden)]
pub fn search_all_positions(cells: &Ft4Cells, n: usize) -> Vec<Ft4CellsCand> {
    let mut all: Vec<Ft4CellsCand> = Vec::new();
    for b in CARRIER_BIN_MIN..=CARRIER_BIN_MAX {
        for r0 in R0_MIN..=R0_MAX {
            all.push(Ft4CellsCand {
                carrier_bin: b,
                row0: r0,
                score: score_at(cells, b, r0),
                rate: cells.rate(),
            });
        }
    }
    all.sort_by_key(|c| core::cmp::Reverse(c.score));
    select(&all, n)
}

/// The search's scoring alone, every position, no heap: the sum of the scores (a measurement of the search's two halves on a board).
#[doc(hidden)]
pub fn score_every_position(cells: &Ft4Cells) -> i64 {
    let mut sum = 0i64;
    for r0 in R0_MIN..=R0_MAX {
        for b in CARRIER_BIN_MIN..=CARRIER_BIN_MAX {
            sum += i64::from(score_at(cells, b, r0));
        }
    }
    sum
}
