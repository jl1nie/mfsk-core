//! `ft4::cells::subtract_symbols_linear` (and `_refined`) on a station whose amplitude and carrier move, against the blocks of four symbols the board's subtraction used: tier A, synthetic, no clock.
//!
//! The station is `synthesize_i16`'s frame times a slow amplitude ripple (a fading envelope, 0.7 Hz, 45 % deep) at 12 and 8 kHz, subtracted at the decoder's own carrier and DT (their error is what the flow's subtraction lives with, `ft4_faded_subtract_depth`). What is left of the frame's power after the subtraction is the subtraction's. **Fails if** the linear amplitude leaves more than
//! -30 dB, or less than 10 dB under the blocks of four, or if `subtract_symbols_linear_refined` (the frame's start refined) is not 4 dB under
//! the linear. (Measured 2026-12-04: linear -36.7 dB, refined -42.7, blocks of four -21.3 at 12 kHz; -35.7, -45.0, -21.1 at 8 kHz.)
#![cfg(all(feature = "ft4", feature = "cells-flow"))]

use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
use mfsk_core::ft4::Ft4;
use mfsk_core::ft4::cells::{
    Ft4CellsOptions, Ft4Rate, GfskPulse, decode_slot_at, subtract_cheap_blocks,
    subtract_symbols_linear, subtract_symbols_linear_refined,
};
use mfsk_core::msg::wsjt77::pack77;

fn residual_db(rate: Ft4Rate, subtract: impl Fn(&mut [i16], &DecodeResult, &mut GfskPulse)) -> f64 {
    let hz = rate.hz() as usize;
    let msg = pack77("CQ", "JL1NIE", "PM95").unwrap();
    let tones = message_to_tones::<Ft4>(&msg);
    let frame = synthesize_i16::<Ft4>(&tones, hz as u32, 1500.0, 9_000);
    let mut audio = vec![0i16; hz * 15 / 2];
    let start = hz / 2 - hz * 48 / 1000; // the lead symbol: 0.5 s - one symbol
    for (i, &s) in frame.iter().enumerate() {
        if let Some(a) = audio.get_mut(start + i) {
            let t = (start + i) as f64 / hz as f64;
            let env = 1.0 + 0.45 * (std::f64::consts::TAU * 0.7 * t + 1.0).sin();
            *a = (f64::from(s) * env / 1.45).round() as i16;
        }
    }
    let power = |a: &[i16]| -> f64 { a.iter().map(|&v| f64::from(v).powi(2)).sum() };
    let before = power(&audio);
    // the decoder's own estimate of the carrier and DT, as the flow subtracts it
    let r = decode_slot_at(&audio, rate, &Ft4CellsOptions::p0_for(rate))
        .into_iter()
        .next()
        .expect("the station decodes");
    let mut pulse = GfskPulse::at(rate);
    subtract(&mut audio, &r, &mut pulse);
    10.0 * (power(&audio) / before).log10()
}

#[test]
fn the_linear_amplitude_subtracts_a_moving_station_deeper_than_blocks_of_four() {
    for rate in [Ft4Rate::Hz12000, Ft4Rate::Hz8000] {
        let linear = residual_db(rate, subtract_symbols_linear);
        let blocks = residual_db(rate, |a, r, p| subtract_cheap_blocks(a, r, p, 4));
        let refined = residual_db(rate, |a, r, p| {
            subtract_symbols_linear_refined(a, r, p, -99.0)
        });
        eprintln!(
            "{} Hz: linear {linear:.1} dB, refined {refined:.1} dB, blocks of four {blocks:.1} dB",
            rate.hz()
        );
        assert!(
            linear < -30.0,
            "{} Hz: linear left {linear:.1} dB",
            rate.hz()
        );
        assert!(
            refined < linear - 4.0,
            "{} Hz: refined {refined:.1} dB, linear {linear:.1} dB",
            rate.hz()
        );
        assert!(
            linear < blocks - 10.0,
            "{} Hz: linear {linear:.1} dB, blocks of four {blocks:.1} dB",
            rate.hz()
        );
    }
}
