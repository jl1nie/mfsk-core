//! The half-dB cells **made while the slot is being captured** (the CoreS3's producer, `docs/notes/S3_CELLS_IMPLEMENTATION_PLAN.md` section 4.3, `PROFILES.md` section 10).
//!
//! [`coarse_sync_gated_cells`](super::coarse_sync_gated_cells) reads the whole slot and makes the store in one go. A board that decodes before the slot has ended has the audio **a block at a time**:
//! [`CellsProducer::advance`] makes every pair of rows whose frames are fully in the audio so far, writes them into the store and marks them filled (`HalfDbCells::mark_filled`), so
//! that the search ([`search_cells`](super::search_cells)) and the decode of the candidates that are [`ready`](super::candidate_ready) can run on a store that is still growing, and
//! [`finish`](CellsProducer::finish) makes the rest (the last frames reach past the slot's end, where the audio is zero) at the slot's end.
//!
//! It is **not a second demux**: [`Framer`] and [`demux_pair`] are the code of the whole-slot demux (`spectrogram_cells_into`), so the cells are bit for bit the whole-slot flow's
//! for the same audio and the same gain (`tests/cells_producer.rs`). The one thing it cannot have is the slot's peak (the gain `shift`): the caller gives it, from the first second of
//! the slot (what `stage1_inc` does) or the previous slot's. A row never reads a sample the caller has not yet given.

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;

use num_complex::Complex;

use crate::engine::fft::Fft16;

use super::coarse_lib::{HalfDbCells, TONE_BINS, carrier_bins_of};
use super::coarse_sync::GatedSearch;
use super::spectrogram::{Framer, HalfDb, cell_gain_for_peak, demux_pair, hann_q15};
use super::types::Ft8Rate;

/// The gain `shift` of a slot whose largest sample magnitude is `peak_abs` (what the whole-slot flow reads from the slot): the peak lands at twice the FFT size, at most 8 doublings.
pub fn gain_shift_for_peak(peak_abs: i32) -> u32 {
    cell_gain_for_peak(peak_abs)
}

/// A producer of one slot's cells. Reusable: [`restart`](Self::restart) for the next slot.
pub struct CellsProducer {
    rate: Ft8Rate,
    /// Bins of the demux band (`first_bin ..`), as `coarse_sync_gated_cells` makes them.
    lo: usize,
    hi: usize,
    shift: u32,
    store: HalfDbCells,
    fft: Box<dyn Fft16>,
    win_q15: Vec<i16>,
    buf: Vec<Complex<i16>>,
    fa: Vec<i16>,
    fb: Vec<i16>,
    /// Pairs of rows made.
    pairs: usize,
}

impl CellsProducer {
    /// A producer for `search`'s band at `rate` with the gain `shift`. `None` unless `rate` is the 8 kHz cells rate (`Ft8Rate::coarse_ft8lib`) and the band is not empty.
    pub fn new(rate: Ft8Rate, search: &GatedSearch, shift: u32) -> Option<Self> {
        if !rate.coarse_ft8lib() {
            return None;
        }
        let (ia, ib) = carrier_bins_of(search.freq_min, search.freq_max, rate)?;
        let (lo, hi) = (ia, ib + TONE_BINS);
        let (nfft, n_time) = (rate.nfft(), rate.nmax() / rate.cells_nstep() - 3);
        assert!(
            n_time % 2 == 0,
            "the producer makes pairs of rows: an even slot"
        );
        let flen = if rate.coarse_hann_2t() {
            nfft
        } else {
            rate.nsps()
        };
        let mut planner = crate::engine::fft::default_planner_16();
        Some(Self {
            rate,
            lo,
            hi,
            shift,
            store: HalfDbCells::new(rate, ia, hi - lo, n_time),
            fft: planner.plan_forward(nfft),
            win_q15: if rate.coarse_hann_2t() {
                hann_q15(nfft)
            } else {
                Vec::new()
            },
            buf: vec![Complex::new(0i16, 0i16); nfft],
            fa: vec![0i16; flen],
            fb: vec![0i16; flen],
            pairs: 0,
        })
    }

    /// Begin the next slot with the gain `shift`: the store is emptied (no row filled), the memory kept.
    pub fn restart(&mut self, shift: u32) {
        self.shift = shift;
        self.pairs = 0;
        self.store.clear();
    }

    /// The cells so far (`filled_rows` of them).
    pub fn store(&self) -> &HalfDbCells {
        &self.store
    }

    /// The store, the producer given up: its transform and its frame buffers (about 46 KB at 8 kHz with the board's planner) are freed
    /// before the search and the decode, which read only the store. For a target whose heap peak is the store plus the larger of the
    /// producer's buffers and the search's (`docs/notes/ICAP_FIT.md`). A producer kept for the next slot ([`restart`](Self::restart))
    /// keeps them instead.
    pub fn into_store(self) -> HalfDbCells {
        self.store
    }

    /// The store, for a search that writes into it (the subtraction passes).
    pub fn store_mut(&mut self) -> &mut HalfDbCells {
        &mut self.store
    }

    /// Pairs of rows made.
    pub fn pairs(&self) -> usize {
        self.pairs
    }

    /// Rows in the slot.
    pub fn rows(&self) -> usize {
        self.store.n_time()
    }

    /// The last sample (exclusive) the frames of pair `jj` read.
    fn pair_end(&self, jj: usize) -> usize {
        let nstep = self.rate.cells_nstep();
        let lead = if self.rate.coarse_hann_2t() {
            self.rate.nsps() / 2
        } else {
            0
        };
        let flen = self.fa.len();
        (2 * jj + 1) * nstep + flen - lead
    }

    /// Pair `jj` from `audio`, whose first sample is the slot's sample `first` (0 for the whole slot).
    fn make_pair(&mut self, audio: &[i16], first: usize, jj: usize) {
        let nstep = self.rate.cells_nstep();
        let hann = self.rate.coarse_hann_2t();
        let lead = if hann { self.rate.nsps() / 2 } else { 0 };
        let (gain_num, gain_den) = self.rate.input_gain();
        let flen = self.fa.len();
        let read = |start: i64, out: &mut [i16]| {
            // a sample before `first` was dropped by the caller: reading it would make a wrong row, so that is a bug of the caller, not a zero
            assert!(
                start + out.len() as i64 <= 0 || start.max(0) as usize >= first,
                "the producer needs slot sample {} but the window starts at {first}",
                start.max(0)
            );
            // the part of `out` that lies inside the window is one slice copy (a per-sample range check with `i64` indices cost 250 k instructions a pair on a
            // 32-bit core, 23 M a slot); what lies before the slot's start or past the audio's end is zero
            out.fill(0);
            let lo = start.max(first as i64);
            let hi = (start + out.len() as i64).min((first + audio.len()) as i64);
            if lo < hi {
                out[(lo - start) as usize..(hi - start) as usize]
                    .copy_from_slice(&audio[lo as usize - first..hi as usize - first]);
            }
        };
        read((2 * jj * nstep) as i64 - lead as i64, &mut self.fa);
        read(((2 * jj + 1) * nstep) as i64 - lead as i64, &mut self.fb);
        let framer = Framer {
            flen,
            shift: self.shift,
            win_q15: &self.win_q15,
            hann,
            gain_num,
            gain_den,
        };
        framer.pack(&mut self.buf, &self.fa, Some(&self.fb));
        self.fft.process(&mut self.buf);
        let (ra, rb) = self.store.row_pair_mut(2 * jj);
        demux_pair(
            &self.buf,
            self.rate.nfft(),
            self.lo,
            self.hi,
            HalfDb,
            ra,
            rb,
        );
        self.pairs = jj + 1;
        self.store.mark_filled(2 * (jj + 1));
    }

    /// Make every pair of rows whose frames lie entirely in `audio[..available]` (the slot's samples so far, from the slot's start; `audio` may be longer, its samples past `available` are
    /// **not read**). Returns the rows filled.
    pub fn advance(&mut self, audio: &[i16], available: usize) -> usize {
        let avail = available.min(audio.len());
        self.advance_window(&audio[..avail], 0)
    }

    /// The slot has ended with `audio` (its samples; fewer than a slot's are read as zero beyond them): make the remaining pairs and the odd row, if any. Returns the rows filled.
    pub fn finish(&mut self, audio: &[i16]) -> usize {
        self.finish_window(audio, 0)
    }

    /// The first slot sample the next pair reads: every sample before it can be dropped (a pair reads `[2 jj nstep - lead, (2 jj + 1) nstep + flen - lead)` and the pairs
    /// come in order). At 8 kHz a pair reads 3 200 samples and the next starts 1 280 later, so a caller that keeps the audio from here on holds about 3 200 to 4 500 samples
    /// whatever the slot's length, where the whole slot is 120 000.
    pub fn first_needed(&self) -> usize {
        let lead = if self.rate.coarse_hann_2t() {
            self.rate.nsps() / 2
        } else {
            0
        };
        (2 * self.pairs * self.rate.cells_nstep()).saturating_sub(lead)
    }

    /// [`advance`](Self::advance) for a caller that does not keep the slot: `window` is the slot's samples `first .. first + window.len()` (so `first + window.len()` have arrived),
    /// and `first` must not be after [`first_needed`](Self::first_needed). The cells are bit for bit those of `advance` on the whole slot (`tests/cells_producer.rs`).
    pub fn advance_window(&mut self, window: &[i16], first: usize) -> usize {
        let n_pairs = self.rows() / 2;
        let avail = first + window.len();
        while self.pairs < n_pairs && self.pair_end(self.pairs) <= avail {
            let jj = self.pairs;
            self.make_pair(window, first, jj);
        }
        self.store.filled_rows()
    }

    /// [`finish`](Self::finish) for a caller that does not keep the slot: `window` is the slot's samples `first .. first + window.len()`, the last it has; beyond them the
    /// audio is zero.
    pub fn finish_window(&mut self, window: &[i16], first: usize) -> usize {
        let n_pairs = self.rows() / 2;
        while self.pairs < n_pairs {
            let jj = self.pairs;
            self.make_pair(window, first, jj);
        }
        self.store.filled_rows()
    }
}
