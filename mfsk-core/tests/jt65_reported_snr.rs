// SPDX-License-Identifier: GPL-3.0-only
//! The SNR JT65 reports tracks the SNR injected, over -22..-10 dB (tier B: the signal is synthesised in the test, noise
//! from a fixed seed, nothing read from a gitignored corpus).
//!
//! Replaces `jt65_sweep.rs`'s `jt65_reported_snr_tracks_injected`, which read the `jt65_sweep` corpus and skipped
//! without it. The reference is the same: an S/N in WSJT-X's 2500 Hz reference bandwidth, which `jt65sim -s` injects
//! (`sig = sqrt(2 * 2500 / 6000) * 10^(snr/20)` against unit noise) and which a real `jt9 -6 -b A` reports within about
//! 1 dB across this range (measured 2026-08-11 and again 2026-12-11 by `scripts/calibrate_sim_snr.py`: -0.05 .. -1.3 dB).
//!
//! **Restricted to -22..-10 dB on purpose.** Above about -5 dB real `jt9` clamps its display to -1
//! (`jt65_decode.f90:254-255`); below -22 dB decodes get too sparse for a per-cell mean.
#![cfg(all(feature = "full", any(feature = "fft-rustfft", feature = "fft-extern")))]

use mfsk_core::decoder::{DecodeParams, Decoder, SlotInput};
use mfsk_core::jt65::tx::synthesize_standard;
use mfsk_core::{Jt65, Mode};

const FS: usize = 12_000;
const TRIALS: u32 = 6;
/// Per-cell mean error budget. Measured -0.3 .. -1.2 dB across the window on the `jt65sim` corpus.
const MEAN_ERR_TOL_DB: f32 = 2.5;
const MIN_DECODES_PER_CELL: usize = 4;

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
fn jt65_reported_snr_tracks_injected() {
    let start = Mode::Jt65.meta().tx_start_offset_s;
    let lead = (start * FS as f32).round() as usize;
    let mut worst: Option<(i32, f32)> = None;
    for snr in [-22i32, -20, -18, -16, -14, -12, -10] {
        // `jt65sim`'s level against unit noise (module doc).
        let amp = (2.0f32 * 2500.0 / 6000.0).sqrt() * 10f32.powf(snr as f32 / 20.0);
        let sig =
            synthesize_standard("CQ", "JL1NIE", "PM95", FS as u32, 1500.0, amp).expect("synth");
        let mut errs = Vec::new();
        for trial in 0..TRIALS {
            let mut n = Noise(0x9E37_79B9 ^ ((snr + 100) as u32 * 7919) ^ ((trial + 1) * 104_729));
            let mut audio: Vec<f32> = (0..60 * FS).map(|_| n.gauss()).collect();
            for (a, s) in audio[lead..].iter_mut().zip(&sig) {
                *a += s;
            }
            let p = DecodeParams::for_band((1400.0, 1600.0));
            let out = Decoder::<Jt65>::new(p).decode(&SlotInput::f32(&audio));
            if let Some(r) = out.rows.iter().find(|r| {
                r.decoded.text == "CQ JL1NIE PM95" && (r.decoded.freq_hz - 1500.0).abs() <= 5.0
            }) {
                errs.push(r.decoded.snr_db - snr as f32);
            }
        }
        if errs.len() < MIN_DECODES_PER_CELL {
            eprintln!(
                "  injected {snr:>4} dB  only {}/{TRIALS} decoded",
                errs.len()
            );
            if snr >= -20 {
                panic!(
                    "JT65 decoded {}/{TRIALS} at {snr} dB: recall regressed",
                    errs.len()
                );
            }
            continue;
        }
        let mean = errs.iter().sum::<f32>() / errs.len() as f32;
        eprintln!(
            "  injected {snr:>4} dB  n={}  mean err {mean:+.2} dB",
            errs.len()
        );
        if worst.is_none_or(|(_, w)| mean.abs() > w.abs()) {
            worst = Some((snr, mean));
        }
    }
    let (snr, mean) = worst.expect("no cell reached the minimum decodes");
    assert!(
        mean.abs() <= MEAN_ERR_TOL_DB,
        "JT65 reported SNR at injected {snr} dB is off by {mean:+.2} dB on average (tolerance +-{MEAN_ERR_TOL_DB}); \
         check `jt65::rx::demodulate_aligned`'s bandwidth offset and the [-30, -1] clamp (jt65_decode.f90:254-255)"
    );
}
