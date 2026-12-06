//! The cells flow and a strong signal with copies of itself (tier A, synthetic): one FT8 message at about +25 dB, amplitude-modulated at 100 Hz (`1 + m cos`, the
//! sidebands about -21 dB, as an IC-705 into a dummy load measured on 2026-12-06), in noise. Its copies 100 Hz either side decode too, and the cells search ranks
//! the main under a copy (the score is normalised by the local baseline, which the main's own sidebands raise), so a flow that keeps the first decode of a message
//! reports the copy's place and SNR (`dumps/txmon2_*/085115`: `jt9` +29 dB at 1 474 Hz, the cells flow +9 dB at 1 375 Hz).
//!
//! **Fails if** a preset's decode of the message is more than 10 Hz from the carrier (it reported a copy's place).
#![cfg(all(feature = "cells-flow", feature = "internal-testing"))]
#[allow(dead_code)]
mod common;

use common::channel::AwgnChannel;
use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
use mfsk_core::ft8::Ft8;
use mfsk_core::ft8::decode_block::{CellsOptions, Ft8Rate, decode_block_cells_with};
use mfsk_core::msg::wsjt77::{pack77, unpack77};

const FS: usize = 8_000;
const F0: f32 = 1_500.0;

/// The slot (15 s at 8 kHz): the message from 0.5 s at `amp`, its amplitude times `1 + depth cos(2 pi 100 t)`, plus white noise of `sigma` (per sample).
fn slot(amp: i16, depth: f32, sigma: f32, seed: u64) -> Vec<i16> {
    let bits = pack77("CQ", "JL1NIE", "PM95").expect("pack");
    let tones = message_to_tones::<Ft8>(&bits);
    let w = synthesize_i16::<Ft8>(&tones, FS as u32, F0, amp);
    let mut x = vec![0f32; 15 * FS];
    let start = FS / 2;
    for (i, &v) in w.iter().enumerate() {
        let t = (start + i) as f32 / FS as f32;
        x[start + i] = v as f32 * (1.0 + depth * (2.0 * core::f32::consts::PI * 100.0 * t).cos());
    }
    AwgnChannel::new(sigma, seed).apply(&mut x);
    x.iter()
        .map(|&v| v.round().clamp(-32_768.0, 32_767.0) as i16)
        .collect()
}

#[test]
fn a_strong_signal_with_copies_is_reported_at_its_own_place() {
    // +25 dB in 2 500 Hz: (A^2 / 2) / (sigma^2 * 2 500 / 4 000) = 10^2.5, so sigma = A / 19.9
    let amp = 8_000i16;
    let sigma = amp as f32 / 19.9;
    // sidebands at -21 dB each: m / 2 = 10^(-21 / 20)
    let depth = 2.0 * 10f32.powf(-21.0 / 20.0);
    for (name, o) in [
        ("p0_window", CellsOptions::p0_window()),
        ("p1_late", CellsOptions::p1_late()),
    ] {
        for seed in 1..=3u64 {
            let x = slot(amp, depth, sigma, seed);
            let out = decode_block_cells_with(&x, Ft8Rate::Hz8000, &o.search(), &o).expect("8 kHz");
            let d: Vec<_> = out
                .iter()
                .filter(|d| {
                    unpack77(d.message77()).is_some_and(|m| {
                        m.split_whitespace().collect::<Vec<_>>() == ["CQ", "JL1NIE", "PM95"]
                    })
                })
                .collect();
            assert_eq!(
                d.len(),
                1,
                "{name}, seed {seed}: the message once, {} times",
                d.len()
            );
            assert!(
                (d[0].freq_hz - F0).abs() <= 10.0,
                "{name}, seed {seed}: decoded at {:.1} Hz ({:+.0} dB), the carrier is at {F0} Hz: a copy's place",
                d[0].freq_hz,
                d[0].snr_db
            );
        }
    }
}

/// `p2_late` (what `mfsk-serve`'s `slot_sic` runs, three SIC passes over the whole slot) on the same signal at +25 dB with copies at -21 dB, and at +40 dB
/// with copies at -30 dB (the IC-705 streamed into the dummy load, 2026-12-06). **Fails if** the message is reported once at a place more than 10 Hz from
/// the carrier, or not exactly once.
#[test]
fn p2_late_reports_a_strong_signal_at_its_own_place() {
    for (snr_db, side_db) in [(25.0f32, -21.0f32), (40.0, -30.0)] {
        let amp = 8_000i16;
        // (A^2 / 2) / (sigma^2 * 2 500 / 4 000) = 10^(snr / 10)
        let sigma = amp as f32 / (0.8f32 * 10f32.powf(snr_db / 10.0)).sqrt();
        let depth = 2.0 * 10f32.powf(side_db / 20.0);
        let o = CellsOptions::p2_late();
        for seed in 1..=3u64 {
            let x = slot(amp, depth, sigma, seed);
            let out = decode_block_cells_with(&x, Ft8Rate::Hz8000, &o.search(), &o).expect("8 kHz");
            let d: Vec<_> = out
                .iter()
                .filter(|d| unpack77(d.message77()).is_some_and(|m| m.contains("JL1NIE")))
                .collect();
            assert_eq!(
                d.len(),
                1,
                "+{snr_db} dB, seed {seed}: the message once, {} times",
                d.len()
            );
            assert!(
                (d[0].freq_hz - F0).abs() <= 10.0,
                "+{snr_db} dB, seed {seed}: decoded at {:.1} Hz ({:+.0} dB): a copy's place",
                d[0].freq_hz,
                d[0].snr_db
            );
        }
    }
}

/// The IC-705's own transmission, recorded: `JA9SIM JL1NIE PM95` from the board's QSO machine into a dummy load, the SpyServer's IQ (7 041 kHz, 2026-12-06
/// 12:48:15) turned into the slot's 8 kHz USB audio without clipping (`embedded-poc/assets/ic705/tx_copies_8k.wav`). `jt9` decodes it at 1 476 Hz, +38 dB;
/// the cells flow decodes it at twenty places 100 Hz apart (the transmitter's copies, to +-1 kHz), its own with 1 hard error and its strongest copies with 0.
/// **Fails if** a preset reports the message more than 10 Hz from 1 475 Hz (before the clean-decode rule: 1 575-1 576 Hz, +4 dB, in all three).
#[test]
fn the_ic705s_recorded_transmission_is_reported_at_its_own_place() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../embedded-poc/assets/ic705/tx_copies_8k.wav"
    );
    let b = std::fs::read(path).expect("the vendored recording (missing = failure)");
    let x: Vec<i16> = b[44..]
        .chunks(2)
        .map(|c| i16::from_le_bytes([c[0], c[1]]))
        .collect();
    assert_eq!(x.len(), 120_000, "15 s at 8 kHz");
    for (name, o) in [
        ("p0_window", CellsOptions::p0_window()),
        ("p1_late", CellsOptions::p1_late()),
        ("p2_late", CellsOptions::p2_late()),
    ] {
        let out = decode_block_cells_with(&x, Ft8Rate::Hz8000, &o.search(), &o).expect("8 kHz");
        let d: Vec<_> = out
            .iter()
            .filter(|d| unpack77(d.message77()).is_some_and(|m| m.contains("JL1NIE")))
            .collect();
        assert_eq!(d.len(), 1, "{name}: the message once, {} times", d.len());
        assert!(
            (d[0].freq_hz - 1_475.0).abs() <= 10.0,
            "{name}: decoded at {:.1} Hz ({:+.0} dB), the transmission is at 1 475 Hz: a copy's place",
            d[0].freq_hz,
            d[0].snr_db
        );
    }
}
