//! The FT4 cells flow at 8 kHz on mfsk-core's own FFT (`engine::fft::BuiltinPlanner` / `BuiltinPlanner16`), as an app with no FFT
//! library runs it (`docs/notes/ICAP_FIT.md`): the WSJT-X recording resampled to 8 kHz against `jt9`'s list, the same floor and
//! `max_extra: 0` as `ft4_cells_8k`'s rustfft run. Built only without `fft-rustfft` (the factories below are the `fft-extern` ones):
//!
//! ```sh
//! MFSK_REQUIRE_CORPUS=1 cargo test -p mfsk-core --release --no-default-features \
//!   --features std,ft4,ft8,cells-flow,fft-extern,internal-testing --test ft4_cells_8k_builtin_fft
//! ```
//!
//! Fails if the built-in f32 transform (the 1 536-point SNR periodogram) or the 768-point row transform it hands out loses a station
//! the rustfft run decodes, decodes a phantom, or moves a decode's DT or SNR by more than 0.05 from the rustfft run's (the
//! rustfft run's decodes are written below, from `ft4_cells_8k`'s output on 2026-12-03).
#![cfg(all(
    feature = "ft4",
    feature = "ft8",
    feature = "cells-flow",
    feature = "fft-extern",
    not(feature = "fft-rustfft")
))]

#[allow(dead_code)]
mod common;

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::fft::{BuiltinPlanner, BuiltinPlanner16, FftPlanner, FftPlanner16};
use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::ft4::cells::{Ft4CellsOptions, Ft4Rate, decode_slot_at};
use mfsk_core::msg::wsjt77::unpack77;

#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner() -> Box<dyn FftPlanner> {
    Box::new(BuiltinPlanner)
}
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner_16() -> Box<dyn FftPlanner16> {
    Box::new(BuiltinPlanner16)
}

fn text(r: &DecodeResult) -> String {
    unpack77(r.message77()).unwrap_or_default()
}

#[test]
fn ft4_cells_8k_on_the_builtin_fft_against_jt9() {
    use common::ft4_golden::FT4_FULL_REFERENCE;
    use common::golden::{DecodeView, GoldenSet, Tolerances, assert_golden};
    /// `ft4_cells_8k`'s floor (the rustfft run, 10 of 14 on 2026-12-03).
    const MIN_HITS_8K: usize = 10;
    const ABOVE_BAND: [&str; 3] = ["K4SQC VE3RX RR73", "CQ RU W1QA FN32", "CQ RU WS4WW FM17"];
    const R8: Ft4Rate = Ft4Rate::Hz8000;
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .expect("the vendored golden/ft4 recording");
    let raw = common::load_wav_i16_opt(&path).expect("12 kHz mono PCM-16");
    let mut a12 = vec![0i16; 90_000];
    let n = raw.len().min(a12.len());
    a12[..n].copy_from_slice(&raw[..n]);
    let a8 = resample_to_8k(&a12, 12_000);
    let out: Vec<_> = decode_slot_at(&a8, R8, &Ft4CellsOptions::p0_for(R8))
        .into_iter()
        .filter(|r| !(r.freq_hz > 2700.0 && ABOVE_BAND.contains(&text(r).as_str())))
        .collect();
    for r in &out {
        eprintln!(
            "builtin: {:>6.1} Hz {:+.2} s {:+.1} dB {}",
            r.freq_hz,
            r.dt_sec,
            r.snr_db,
            text(r)
        );
    }
    // `ft4_cells_8k_wsjtx_recording_against_jt9`'s decodes on rustfft: text, DT, SNR (2026-12-04, since `resample_to_8k` takes 12 kHz to 8 kHz by a polyphase
    // low-pass: 11, `NZ7P WA7JAY 589 CA` added; 10 on 2026-12-03)
    const RUSTFFT: [(&str, f32, f32); 11] = [
        ("N1TRK N4FKH 569 VA", -0.221, -9.97),
        ("N1TRK KB7RUQ RR73", -0.436, -9.54),
        ("W9JA PY2APK RRR", -0.304, -6.53),
        ("CQ RU AB5XS EM12", -0.065, -7.18),
        ("KB0VHA KA1YQC R 539 MA", 0.270, 15.46),
        ("CQ RU N9OY EN43", -0.162, -3.61),
        ("K1JT WB4HXE 559 GA", 0.198, -10.97),
        ("VE3LON K7RL R 549 WA", 0.296, 5.22),
        ("WD9IGY KX1X 73", 0.219, -1.65),
        ("NI6G W7DRW 569 AZ", -0.260, -7.00),
        ("NZ7P WA7JAY 589 CA", 0.107, -12.72),
    ];
    assert_eq!(out.len(), RUSTFFT.len(), "the rustfft run's 11 decodes");
    for (t, dt, snr) in RUSTFFT {
        let r = out
            .iter()
            .find(|r| text(r) == t)
            .unwrap_or_else(|| panic!("{t}: decoded on rustfft, lost on the built-in FFT"));
        assert!(
            (r.dt_sec - dt).abs() <= 0.05 && (r.snr_db - snr).abs() <= 0.05,
            "{t}: DT {:+.2} SNR {:+.1} on the built-in FFT, {dt:+.2} {snr:+.1} on rustfft",
            r.dt_sec,
            r.snr_db
        );
    }
    assert_golden(
        &out,
        &GoldenSet {
            name: "FT4 000000_000002.wav at 8 kHz, cells flow on the built-in FFT",
            expected: FT4_FULL_REFERENCE,
            min_hits: MIN_HITS_8K,
            max_extra: 0,
        },
        Tolerances {
            freq_hz: 12.0,
            dt_sec: 0.3,
            snr_db: 2.0,
        },
        |d| DecodeView {
            msg: text(d),
            freq_hz: d.freq_hz,
            dt_sec: d.dt_sec,
            // `W9JA PY2APK RRR` is held to `jt9`'s SNR by name in `ft4_cells_8k` (3 dB) and to the rustfft run's above (0.05 dB)
            snr_db: (text(d) != "W9JA PY2APK RRR").then_some(d.snr_db),
        },
    );
}
