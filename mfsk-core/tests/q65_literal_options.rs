//! The crate's four additions to WSJT-X's Q65 flow (`q65_dec0` / `q65_decode`, #796), each an option that is off by
//! default: what each one adds, and that the default is WSJT-X's.

#![cfg(feature = "q65")]

#[allow(dead_code)]
mod common;

use common::channel::AwgnChannel;
use mfsk_core::__internal::q65::DecodeRequest;
use mfsk_core::q65::search::default_search_params;
use mfsk_core::q65::{Q65d60, synthesize_standard_flagged_for};

const FS: u32 = 12_000;
const FREQ: f32 = 1500.0;

fn d60_slot(sigma: f32, seed: u64) -> Vec<f32> {
    let mut a =
        synthesize_standard_flagged_for::<Q65d60>("K1ABC", "JA1ABC", "-15", false, FS, FREQ, 1.0)
            .unwrap();
    a.resize(60 * FS as usize, 0.0);
    AwgnChannel::new(sigma, seed).apply(&mut a);
    a
}

fn hits(
    sigma: f32,
    seeds: u64,
    f: impl Fn(DecodeRequest<'_, Q65d60>) -> DecodeRequest<'_, Q65d60>,
) -> usize {
    (0..seeds)
        .filter(|&s| {
            let a = d60_slot(sigma, s);
            let req = DecodeRequest::<Q65d60>::new(&a, FS, FS as usize, default_search_params());
            f(req)
                .decode()
                .iter()
                .any(|r| r.message == "K1ABC JA1ABC -15")
        })
        .count()
}

/// 12 seeds of D60 `K1ABC JA1ABC -15` at sigma 20 (2026-12-11): the default (`q65_ccf_22` on the smoothed `s1`
/// only) 9, `unsmoothed_sync` 12, `admit_sync_peak` 10. Fails if a flag is ignored (equal to the default) or
/// if it loses what the default finds (fewer).
#[test]
fn unsmoothed_sync_and_admit_sync_peak_each_add_decodes_at_threshold() {
    let off = hits(20.0, 12, |r| r);
    let unsmoothed = hits(20.0, 12, |r| r.unsmoothed_sync(true));
    let admit = hits(20.0, 12, |r| r.admit_sync_peak(true));
    assert!(
        unsmoothed > off,
        "unsmoothed_sync {unsmoothed} vs default {off}"
    );
    assert!(admit > off, "admit_sync_peak {admit} vs default {off}");
}

/// The same options on slots with no signal: no decode, with every option on (precision guard, CLAUDE.md §4).
#[test]
fn every_option_on_decodes_nothing_in_noise() {
    for seed in 0..16u64 {
        let mut a = vec![0.0f32; 60 * FS as usize];
        AwgnChannel::new(20.0, seed).apply(&mut a);
        let got = DecodeRequest::<Q65d60>::new(&a, FS, FS as usize, default_search_params())
            .unsmoothed_sync(true)
            .admit_sync_peak(true)
            .decode();
        assert!(
            got.is_empty(),
            "seed {seed}: {:?}",
            got.iter().map(|r| &r.message).collect::<Vec<_>>()
        );
    }
}

/// Four periods of noise, averaged, with every option on and an AP list at the Rx frequency: no decode (the
/// averaging strategies' precision guard; the rate measured 2026-12-11 on 3000 noise groups was 0 for the AP-list
/// stage).
#[test]
fn every_averaging_option_on_decodes_nothing_in_noise() {
    use mfsk_core::__internal::q65::MultiPeriodRequest;
    use mfsk_core::q65::{Q65a30, standard_qso_codewords};
    let ap = standard_qso_codewords("K1JT", "K9AN", "");
    for seed in 0..6u64 {
        let slots: Vec<Vec<f32>> = (0..4u64)
            .map(|k| {
                let mut a = vec![0.0f32; 30 * FS as usize];
                AwgnChannel::new(20.0, seed * 4 + k).apply(&mut a);
                a
            })
            .collect();
        let refs: Vec<&[f32]> = slots.iter().map(Vec::as_slice).collect();
        let got =
            MultiPeriodRequest::<Q65a30>::new(&refs, FS, FS as usize / 2, default_search_params())
                .ap_list(&ap)
                .rx_freq(1010.0)
                .unsmoothed_sync(true)
                .admit_sync_peak(true)
                .averaged_ap_list(true)
                .averaging_ladder(true)
                .decode();
        assert!(
            got.is_empty(),
            "seed {seed}: {:?}",
            got.iter().map(|r| &r.message).collect::<Vec<_>>()
        );
    }
}

/// `q65_dec_q012` at the Rx frequency with an AP hint (CQ) is a new stage of the single-period scan: noise slots with
/// the Rx frequency and the hint decode nothing, at the deepest depth too (unpruned `ibwa..=ibwb`, every pass).
#[test]
fn q012_at_the_rx_frequency_with_an_ap_hint_decodes_nothing_in_noise() {
    use mfsk_core::msg::ApHint;
    use mfsk_core::q65::rx::GridDepth;
    let hint = ApHint::new().with_call1("CQ");
    for seed in 0..16u64 {
        let mut a = vec![0.0f32; 60 * FS as usize];
        AwgnChannel::new(20.0, 100 + seed).apply(&mut a);
        for depth in [GridDepth::Fast, GridDepth::Deep] {
            let got = DecodeRequest::<Q65d60>::new(&a, FS, FS as usize, default_search_params())
                .ap_hint(&hint)
                .rx_freq(1500.0)
                .ftol(20.0)
                .depth(depth)
                .decode();
            assert!(
                got.is_empty(),
                "seed {seed} {depth:?}: {:?}",
                got.iter().map(|r| &r.message).collect::<Vec<_>>()
            );
        }
    }
}

/// The fading-metric scan and the AP-list scan still run the crate's own two-stage sync (`scan_with`), now with up to
/// 20 candidates a stage (`maxcand`, was 8): noise slots decode nothing through either, with the default cap.
#[test]
fn the_fading_and_the_ap_list_scans_decode_nothing_in_noise() {
    use mfsk_core::fec::qra::FadingModel;
    use mfsk_core::q65::standard_qso_codewords;
    let ap = standard_qso_codewords("K1JT", "K9AN", "");
    for seed in 0..12u64 {
        let mut a = vec![0.0f32; 60 * FS as usize];
        AwgnChannel::new(20.0, 200 + seed).apply(&mut a);
        let fading = DecodeRequest::<Q65d60>::new(&a, FS, FS as usize, default_search_params())
            .fading(FadingModel::Gaussian, 10.0)
            .decode();
        assert!(fading.is_empty(), "fading, seed {seed}: {fading:?}");
        let list = DecodeRequest::<Q65d60>::new(&a, FS, FS as usize, default_search_params())
            .ap_list(&ap)
            .decode();
        assert!(list.is_empty(), "AP list, seed {seed}: {list:?}");
    }
}
