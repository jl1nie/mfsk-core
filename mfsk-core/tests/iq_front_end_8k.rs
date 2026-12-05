// SPDX-License-Identifier: GPL-3.0-only
//! The IQ front end's 8 kHz output (`IqToAudio::with_audio_rate(.., AudioRate::Hz8000)`) against its 12 kHz output taken to 8 kHz by
//! `resample_to_8k`, through the FT8 cells flow that runs at 8 kHz: a real recording placed as USB in wideband IQ (as `iq_front_end.rs`
//! does), pulled out both ways and decoded with the same options (measured 2026-12-05: the same 11 messages at 184 375 and 192 000 S/s,
//! DT equal, frequency within 0.35 Hz). **Fails if** the 8 kHz window cuts into FT8's 200-3 000 Hz (seen: pass edge 1 kHz, one message
//! changed), or the audio differs enough to change what decodes (seen: the 8 kHz resampler's delay kept, one extra message at 192 kS/s).
//! A delay error under the cells flow's DT resolution is `iq::tests::eight_khz_index_zero_is_iq_sample_zero`'s to catch.
#![cfg(all(
    feature = "ft8",
    feature = "fft-rustfft",
    feature = "cells-flow",
    feature = "internal-testing"
))]

use std::collections::BTreeMap;

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::ft8::decode_block::{CellsOptions, Ft8Rate, GatedSearch, decode_block_cells_with};
use mfsk_core::iq::{AudioRate, IqSampleFormat, IqStream, IqToAudio};

#[allow(dead_code)]
mod common;
use common::iq::synth_iq;

const QSO3: &str = asset_path!("qso3_busy.wav");

/// The front end's audio at `rate`, as `i16` (double-sideband IQ puts half the amplitude in the wanted sideband).
fn audio(iq: &[(f32, f32)], stream: IqStream, dial_hz: f64, rate: AudioRate) -> Vec<i16> {
    let mut fe = IqToAudio::with_audio_rate(stream, dial_hz, rate).expect("front end");
    let mut out = Vec::new();
    for block in iq.chunks(30_011) {
        let v: Vec<f32> = block.iter().flat_map(|&(i, q)| [i, q]).collect();
        fe.push_cf32(&v, &mut out);
    }
    out.iter()
        .map(|&v| (v * 2.0 * 32_768.0).round().clamp(-32_768.0, 32_767.0) as i16)
        .collect()
}

/// `message77 -> (freq, dt)` of the cells flow at 8 kHz.
fn cells(a8: &[i16]) -> BTreeMap<Vec<u8>, (f32, f32)> {
    decode_block_cells_with(
        a8,
        Ft8Rate::Hz8000,
        &GatedSearch::new(200.0, 3000.0, 1.3, 30),
        &CellsOptions::p0_window(),
    )
    .expect("8 kHz")
    .iter()
    .map(|r| (r.message77().to_vec(), (r.freq_hz, r.dt_sec)))
    .collect()
}

#[test]
fn eight_khz_decodes_what_twelve_taken_to_eight_decodes() {
    let Some(wav) = common::load_wav_i16_opt(QSO3) else {
        common::skip_or_fail("qso3_busy.wav");
        return;
    };
    for (fs, off) in [(184_375u32, -26_000.0), (192_000, 40_000.0)] {
        let center = 14_200_000.0;
        let dial = center + off;
        let iq = synth_iq(&wav, fs, center, dial);
        let stream = IqStream::new(fs, center, IqSampleFormat::Cf32);
        let twelve = cells(&resample_to_8k(
            &audio(&iq, stream, dial, AudioRate::Hz12000),
            12_000,
        ));
        let eight = cells(&audio(&iq, stream, dial, AudioRate::Hz8000));
        let only12: Vec<_> = twelve.keys().filter(|k| !eight.contains_key(*k)).collect();
        let only8: Vec<_> = eight.keys().filter(|k| !twelve.contains_key(*k)).collect();
        let worst_dt = twelve
            .iter()
            .filter_map(|(k, &(_, dt))| eight.get(k).map(|&(_, dt8)| (dt - dt8).abs()))
            .fold(0.0f32, f32::max);
        let worst_f = twelve
            .iter()
            .filter_map(|(k, &(f, _))| eight.get(k).map(|&(f8, _)| (f - f8).abs()))
            .fold(0.0f32, f32::max);
        println!(
            "fs {fs}: 12->8 {} decodes, 8 direct {}, only 12->8 {}, only 8 {}, worst |dDT| {worst_dt:.3} s, |dF| {worst_f:.2} Hz",
            twelve.len(),
            eight.len(),
            only12.len(),
            only8.len()
        );
        assert!(
            twelve.len() >= 10,
            "fs {fs}: the 12 kHz path decoded {}",
            twelve.len()
        );
        assert!(
            only12.is_empty() && only8.is_empty(),
            "fs {fs}: the two paths decode different messages"
        );
        assert!(worst_dt <= 0.010, "fs {fs}: DT moved by {worst_dt} s");
        assert!(worst_f <= 1.0, "fs {fs}: frequency moved by {worst_f} Hz");
    }
}
