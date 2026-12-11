// SPDX-License-Identifier: GPL-3.0-only
//! The SNR FST4 reports tracks the SNR injected, for every sub-mode (tier B: the signal is synthesised in the test, the
//! noise comes from a fixed seed, nothing is read from a gitignored corpus).
//!
//! Replaces `fst4_sweep.rs`'s `fst4_reported_snr_tracks_injected_all_submodes`, which read the `fst4_sweep` corpus and
//! skipped without it. The reference is the same: an S/N in WSJT-X's 2500 Hz reference bandwidth, the level `fst4sim -s`
//! injects (`sig = sqrt(2 * 2500 / 6000) * 10^(snr/20)` against unit noise, `scripts/calibrate_sim_snr.py`).
//!
//! **Message matching is load-bearing.** Taking the first row instead of the one that carries the message admits a
//! spurious low-SNR decode: it once inflated FST4-15's worst error from 1.45 dB to 6.43 dB and produced a fake
//! "FST4-300 is 5 dB off under fading".
#![cfg(all(feature = "full", any(feature = "fft-rustfft", feature = "fft-extern")))]

use mfsk_core::Mode;
use mfsk_core::decoder::{AnyDecoder, DecodeParams, SlotInput};
use mfsk_core::encoder::{TxAudio, encode};

const FS: usize = 12_000;
const TRIALS: u32 = 3;
const MSG: &str = "CQ JL1NIE PM95";
/// Per-sub-mode mean error budget: FST4-300's known ~1.3 dB residual plus the spread of three draws; losing the
/// formula entirely (the generic heuristic) is further out than this.
const MEAN_ERR_TOL_DB: f32 = 2.5;

/// xorshift32 + Box-Muller, seeded per file.
struct Noise(u32);
impl Noise {
    fn uniform(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 as f32 + 1.0) / (u32::MAX as f32 + 2.0)
    }
    fn gauss(&mut self) -> f32 {
        (-2.0 * self.uniform().ln()).sqrt() * (core::f32::consts::TAU * self.uniform()).cos()
    }
}

#[test]
fn fst4_reported_snr_tracks_injected_all_submodes() {
    // (mode, injected SNR): a cell strong enough to decode every trial, weak enough to be a real test.
    for (mode, snr) in [
        (Mode::Fst4S15, -12i32),
        (Mode::Fst4S30, -15),
        (Mode::Fst4S60, -18),
        (Mode::Fst4S120, -21),
        (Mode::Fst4S300, -24),
    ] {
        let meta = mode.meta();
        let slot = (meta.t_slot_s * FS as f32) as usize;
        let lead = (meta.tx_start_offset_s * FS as f32).round() as usize;
        let amp = (2.0f32 * 2500.0 / 6000.0).sqrt() * 10f32.powf(snr as f32 / 20.0);
        let mut tx = TxAudio::new(FS as u32, 1500.0);
        tx.amplitude = amp;
        let sig = encode(mode, MSG).expect("encode").synthesize(&tx);
        let mut errs = Vec::new();
        for trial in 0..TRIALS {
            let mut n = Noise(0x9E37_79B9 ^ ((snr + 100) as u32 * 7919) ^ ((trial + 1) * 104_729));
            let mut audio: Vec<f32> = (0..slot).map(|_| n.gauss()).collect();
            for (a, s) in audio[lead..].iter_mut().zip(&sig) {
                *a += s;
            }
            let mut dec = AnyDecoder::new(
                mode,
                DecodeParams::for_band((100.0, 3000.0)).rx_freq(1500.0),
            );
            let out = dec.decode(&SlotInput::f32(&audio));
            if let Some(r) = out
                .rows
                .iter()
                .find(|r| r.decoded.text == MSG && (r.decoded.freq_hz - 1500.0).abs() <= 5.0)
            {
                errs.push(r.decoded.snr_db - snr as f32);
            }
        }
        assert!(
            !errs.is_empty(),
            "{mode:?} decoded 0/{TRIALS} at {snr} dB: recall regressed"
        );
        let mean = errs.iter().sum::<f32>() / errs.len() as f32;
        eprintln!(
            "  {mode:?} injected {snr:>4} dB  n={}/{TRIALS}  mean err {mean:+.2} dB",
            errs.len()
        );
        assert!(
            mean.abs() <= MEAN_ERR_TOL_DB,
            "{mode:?} reported SNR is off by {mean:+.2} dB on average (tolerance +-{MEAN_ERR_TOL_DB}): check \
             `fst4::baseline::fst4_snr_db`'s `snr_calfac` for this sub-mode and its `xsig * NDOWN` scale correction"
        );
    }
}
