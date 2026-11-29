// SPDX-License-Identifier: GPL-3.0-only
//! The store: one slot's row spectra as half-dB bytes, the FT4 sibling of the FT8 cells' `HalfDbCells`.

use alloc::vec;
use alloc::vec::Vec;

use super::{CARRIER_BIN_MIN, HOP, NSPS, ROW_BINS};

/// One slot's cells: `n_time` rows of [`ROW_BINS`] bins of [`BIN_HZ`](super::BIN_HZ) from bin [`CARRIER_BIN_MIN`], row-major. Row
/// `r` is the power spectrum of the 576 samples from `r * HOP` (zero-padded to 1152, rectangular), in 0.5 dB units of the 32-bit
/// power (the FT8 cells' `half_db`: at most 193, a byte). 285 x 251 bytes, 71.5 kB, for a 6.05 s slot.
///
/// Written a row at a time by [`Ft4CellsProducer`](super::Ft4CellsProducer): a row at or past [`filled_rows`](Self::filled_rows) is
/// not measured, and the search does not read it.
#[derive(Clone, Debug)]
pub struct Ft4Cells {
    n_time: usize,
    filled: usize,
    data: Vec<u8>,
}

impl Ft4Cells {
    /// Rows for a slot of `n_samples` (every row whose 576 samples are in it); 0 for a slot shorter than a symbol.
    pub const fn rows_for(n_samples: usize) -> usize {
        if n_samples < NSPS {
            0
        } else {
            (n_samples - NSPS) / HOP + 1
        }
    }

    /// An empty store (zeroed, no row filled) for a slot of `n_samples`.
    pub fn new(n_samples: usize) -> Self {
        let n_time = Self::rows_for(n_samples);
        Self {
            n_time,
            filled: 0,
            data: vec![0u8; n_time * ROW_BINS],
        }
    }

    /// Rows in the slot.
    pub fn n_time(&self) -> usize {
        self.n_time
    }

    /// Rows measured so far.
    pub fn filled_rows(&self) -> usize {
        self.filled
    }

    /// Bins a row.
    pub fn row_len(&self) -> usize {
        ROW_BINS
    }

    /// The absolute bin of a row's first cell.
    pub fn first_bin(&self) -> usize {
        CARRIER_BIN_MIN
    }

    /// Row `r`, read (all [`ROW_BINS`] cells); `None` past the filled rows.
    pub fn row(&self, r: usize) -> Option<&[u8]> {
        (r < self.filled).then(|| &self.data[r * ROW_BINS..(r + 1) * ROW_BINS])
    }

    /// The cell of absolute bin `bin` in row `r`.
    ///
    /// # Panics
    /// If the row is not filled or the bin is outside the row.
    pub fn cell(&self, r: usize, bin: usize) -> u8 {
        self.row(r).expect("a filled row")[bin - CARRIER_BIN_MIN]
    }

    /// Rows `j` and `j + 1` for writing (the pair one transform makes); `j + 1` may be past the last row, then the second slice is
    /// empty.
    pub(super) fn row_pair_mut(&mut self, j: usize) -> (&mut [u8], &mut [u8]) {
        let end = ((j + 2) * ROW_BINS).min(self.data.len());
        self.data[j * ROW_BINS..end].split_at_mut(ROW_BINS)
    }

    /// Rows `..rows` are measured.
    pub(super) fn mark_filled(&mut self, rows: usize) {
        self.filled = rows.min(self.n_time);
    }

    /// No row filled (the memory kept), for the next slot.
    pub(super) fn clear(&mut self) {
        self.filled = 0;
    }
}
