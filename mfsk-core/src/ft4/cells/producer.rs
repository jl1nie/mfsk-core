// SPDX-License-Identifier: GPL-3.0-only
//! The store's rows, made while the slot is captured (the FT8 cells producer's shape: two rows a transform, the FT8 cells' framer
//! and demux, so a row's bytes are the same whichever way the audio arrives).

use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;

use num_complex::Complex;

use crate::engine::fft::Fft16;
use crate::ft8::decode_block::spectrogram::{Framer, HalfDb, demux_pair};

use super::store::Ft4Cells;
use super::{CARRIER_BIN_MIN, Ft4Rate, ROW_BINS};

/// Where a slot's peak is brought before the transform: the 1152-point sc16 FFT has a gain of `1/128`, and a full-scale tone of
/// one symbol then reads `peak x 576 / 2 / 128` in its bin, 9 216 at this peak: inside an `i16`, with the noise of a quiet band
/// still several LSB above the rounding. At 8 kHz the 768-point transform has the same gain and a symbol 384 samples: a tone reads
/// 2/3 of that (6 144, 3.5 dB lower in every cell, which the search's differences do not see), and the noise per bin the same 2/3
/// of its power for audio of the same noise density.
const TARGET_PEAK: i32 = 4096;
/// The most the gain doubles.
const MAX_SHIFT: u32 = 8;

/// The left shift that brings a slot peak of `peak_abs` to [`TARGET_PEAK`] (at most 8 doublings; none for a louder slot).
pub fn ft4_gain_shift_for_peak(peak_abs: i32) -> u32 {
    let mut shift = 0;
    while (peak_abs.max(1) << shift) < TARGET_PEAK && shift < MAX_SHIFT {
        shift += 1;
    }
    shift
}

/// A producer of one slot's cells. Reusable: [`restart`](Self::restart) for the next slot.
pub struct Ft4CellsProducer {
    shift: u32,
    store: Ft4Cells,
    fft: Box<dyn Fft16>,
    buf: Vec<Complex<i16>>,
    fa: Vec<i16>,
    fb: Vec<i16>,
    /// Pairs of rows made.
    pairs: usize,
}

impl Ft4CellsProducer {
    /// A producer for a slot of `n_samples` of 12 kHz audio with the gain `shift` ([`ft4_gain_shift_for_peak`] of the slot's peak, or of
    /// the first second's: a row's bytes depend on it).
    pub fn new(n_samples: usize, shift: u32) -> Self {
        Self::new_at(Ft4Rate::Hz12000, n_samples, shift)
    }

    /// [`new`](Self::new) for audio at `rate` (the transform `rate.nfft()` points: 1 152 or 768).
    pub fn new_at(rate: Ft4Rate, n_samples: usize, shift: u32) -> Self {
        Self::with_fft_at(
            rate,
            n_samples,
            shift,
            crate::engine::fft::default_planner_16().plan_forward(rate.nfft()),
        )
    }

    /// [`new`](Self::new) with the caller's 1152-point transform (a board comparing its FFT with another, a test).
    ///
    /// # Panics
    /// If `fft` is not 1152 points.
    pub fn with_fft(n_samples: usize, shift: u32, fft: Box<dyn Fft16>) -> Self {
        Self::with_fft_at(Ft4Rate::Hz12000, n_samples, shift, fft)
    }

    /// [`with_fft`](Self::with_fft) at `rate`: the caller's `rate.nfft()`-point transform, of gain `1/128` (the sc16 contract).
    ///
    /// # Panics
    /// If `fft` is not `rate.nfft()` points.
    pub fn with_fft_at(rate: Ft4Rate, n_samples: usize, shift: u32, fft: Box<dyn Fft16>) -> Self {
        let (nfft, nsps) = (rate.nfft(), rate.nsps());
        assert_eq!(
            fft.len(),
            nfft,
            "Ft4CellsProducer::with_fft: a {nfft}-point transform"
        );
        Self {
            shift,
            store: Ft4Cells::new_at(rate, n_samples),
            fft,
            buf: vec![Complex::new(0i16, 0i16); nfft],
            fa: vec![0i16; nsps],
            fb: vec![0i16; nsps],
            pairs: 0,
        }
    }

    /// Begin the next slot (of the same length) with the gain `shift`: no row filled, the memory kept.
    pub fn restart(&mut self, shift: u32) {
        self.shift = shift;
        self.pairs = 0;
        self.store.clear();
    }

    /// The cells so far.
    pub fn store(&self) -> &Ft4Cells {
        &self.store
    }

    /// Rows in the slot.
    pub fn rows(&self) -> usize {
        self.store.n_time()
    }

    fn n_pairs(&self) -> usize {
        self.rows().div_ceil(2)
    }

    /// The last sample (exclusive) pair `jj` reads: its second row's frame, or the first's when the slot has an odd row last.
    fn pair_end(&self, jj: usize) -> usize {
        let last = (2 * jj + 1).min(self.rows() - 1);
        let rate = self.store.rate();
        last * rate.hop() + rate.nsps()
    }

    fn make_pair(&mut self, audio: &[i16], jj: usize) {
        let second = 2 * jj + 1 < self.rows();
        let read = |start: usize, out: &mut [i16]| {
            for (i, o) in out.iter_mut().enumerate() {
                *o = audio.get(start + i).copied().unwrap_or(0);
            }
        };
        let rate = self.store.rate();
        read(2 * jj * rate.hop(), &mut self.fa);
        read((2 * jj + 1) * rate.hop(), &mut self.fb);
        let framer = Framer {
            flen: rate.nsps(),
            shift: self.shift,
            win_q15: &[],
            hann: false,
            gain_num: 1,
            gain_den: 1,
        };
        framer.pack(&mut self.buf, &self.fa, second.then_some(&self.fb[..]));
        self.fft.process(&mut self.buf);
        let (ra, rb) = self.store.row_pair_mut(2 * jj);
        let hi = CARRIER_BIN_MIN + ROW_BINS;
        if second {
            demux_pair(&self.buf, rate.nfft(), CARRIER_BIN_MIN, hi, HalfDb, ra, rb);
        } else {
            // one frame in the real part: the demux's second row would be the (zero) imaginary part's; give it a scratch row
            let mut spare = [0u8; ROW_BINS];
            demux_pair(
                &self.buf,
                rate.nfft(),
                CARRIER_BIN_MIN,
                hi,
                HalfDb,
                ra,
                &mut spare,
            );
        }
        self.pairs = jj + 1;
        self.store.mark_filled(2 * (jj + 1));
    }

    /// Make every pair of rows whose frames lie entirely in `audio[..available]` (the slot's samples so far, from its start;
    /// samples past `available` are not read). Returns the rows filled.
    pub fn advance(&mut self, audio: &[i16], available: usize) -> usize {
        let avail = available.min(audio.len());
        while self.pairs < self.n_pairs() && self.pair_end(self.pairs) <= avail {
            let jj = self.pairs;
            self.make_pair(&audio[..avail], jj);
        }
        self.store.filled_rows()
    }

    /// The slot has ended with `audio` (fewer samples than the slot's are read as zero): make the remaining rows. Returns the rows
    /// filled.
    pub fn finish(&mut self, audio: &[i16]) -> usize {
        while self.pairs < self.n_pairs() {
            let jj = self.pairs;
            self.make_pair(audio, jj);
        }
        self.store.filled_rows()
    }
}
