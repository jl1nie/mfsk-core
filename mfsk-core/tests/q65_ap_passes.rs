//! `Decoder<Q65*>`'s a-priori passes (`q65_ap.f90` as `q65_decode.f90` drives it, #704): what the station and QSO
//! context add to a decode, and that they add nothing in noise.

#![cfg(feature = "q65")]

#[allow(dead_code)]
mod common;

use common::channel::AwgnChannel;
use mfsk_core::decoder::{
    ApMode, Contest, Decodable, DecodeParams, Decoder, QsoProgress, SlotInput,
};
use mfsk_core::q65::{Q65SubMode, Q65a30, Q65d60, Q65e60, synthesize_standard_flagged_for};

const FS: u32 = 12_000;
const FREQ: f32 = 1500.0;
const SEEDS: u64 = 16;
// Measured 2026-12-24 at sigma 24, AP off -> on: RRR 1 -> 16, RR73 3 -> 16, 73 2 -> 16, MyCall with no Rx frequency, sigma 22: 3 -> 5.

fn d60_slot(msg: Option<(&str, &str, &str)>, sigma: f32, seed: u64) -> Vec<i16> {
    let mut a = match msg {
        Some((c1, c2, c3)) => {
            synthesize_standard_flagged_for::<Q65d60>(c1, c2, c3, false, FS, FREQ, 1.0).unwrap()
        }
        None => Vec::new(),
    };
    let mut slot = vec![0.0f32; FS as usize];
    slot.append(&mut a);
    slot.resize(60 * FS as usize, 0.0);
    AwgnChannel::new(sigma, seed).apply(&mut slot);
    slot.iter()
        .map(|v| (v * 100.0).clamp(-32_000.0, 32_000.0) as i16)
        .collect()
}

fn hits(params: &DecodeParams, msg: (&str, &str, &str), sigma: f32) -> usize {
    let want = format!("{} {} {}", msg.0, msg.1, msg.2);
    (0..SEEDS)
        .filter(|&seed| {
            Decoder::<Q65d60>::new(params.clone())
                .decode(&SlotInput::i16(&d60_slot(Some(msg), sigma, seed)).period(0))
                .rows
                .iter()
                .any(|r| r.decoded.text.trim() == want)
        })
        .count()
}

fn params(progress: QsoProgress, ap: ApMode) -> DecodeParams {
    DecodeParams::for_band((200.0, 3000.0))
        .rx_freq(FREQ)
        .station("K1ABC", "FN42")
        .qso("JA1ABC", "PM95", progress)
        .ap(ap)
}

#[test]
fn the_station_and_qso_passes_add_decodes_at_threshold() {
    // A call to us: the MyCall pass of `Calling`.
    let msg = ("K1ABC", "JA1XYZ", "PM95");
    // No Rx frequency: the candidate loop alone, where `CqOnly` is the CQ pass alone (the Rx-frequency stage keeps
    // MyCall under `lapcqonly`).
    let band = |ap| {
        let mut p = params(QsoProgress::Calling, ap);
        p.rx_freq_hz = None;
        hits(&p, msg, 22.0)
    };
    let off = band(ApMode::Off);
    let cq_only = band(ApMode::CqOnly);
    let full = band(ApMode::Full);
    eprintln!("MyCall: off {off}, cq_only {cq_only}, full {full}");
    assert!(full > off, "full {full} vs off {off}");
    assert!(full > cq_only, "full {full} vs cq_only {cq_only}");
}

#[test]
fn rogers_pass_reads_every_ending() {
    // iaptype 4 leaves blank / RRR / RR73 / 73 free (`apmask(72:74)=0`), so one pass reads each.
    for end in ["RRR", "RR73", "73"] {
        let msg = ("K1ABC", "JA1ABC", end);
        let off = hits(&params(QsoProgress::Rogers, ApMode::Off), msg, 24.0);
        let full = hits(&params(QsoProgress::Rogers, ApMode::Full), msg, 24.0);
        eprintln!("{end}: off {off}, full {full}");
        assert!(full > off, "{end}: full {full} vs off {off}");
    }
}

#[test]
fn every_pass_decodes_nothing_in_noise() {
    for progress in [
        QsoProgress::Calling,
        QsoProgress::Replying,
        QsoProgress::Rogers,
        QsoProgress::Signoff,
    ] {
        let p = params(progress, ApMode::Full);
        for seed in 0..8 {
            let got = Decoder::<Q65d60>::new(p.clone())
                .decode(&SlotInput::i16(&d60_slot(None, 20.0, seed)).period(0))
                .rows;
            assert!(
                got.is_empty(),
                "{progress:?} seed {seed}: {:?}",
                got.iter().map(|r| &r.decoded.text).collect::<Vec<_>>()
            );
        }
    }
}

/// The other widths: A30 (narrow) and E60 (wide, where the blind pass tries all nine trial widths).
#[test]
fn every_pass_decodes_nothing_in_noise_a30_e60() {
    fn check<P: Q65SubMode + Decodable>(secs: usize) {
        let p = params(QsoProgress::Signoff, ApMode::Full);
        for seed in 0..8 {
            let mut slot = d60_slot(None, 20.0, seed);
            slot.truncate(secs * FS as usize);
            let got = Decoder::<P>::new(p.clone())
                .decode(&SlotInput::i16(&slot).period(0))
                .rows;
            assert!(got.is_empty(), "{secs} s seed {seed}: {}", got.len());
        }
    }
    check::<Q65a30>(30);
    check::<Q65e60>(60);
}

/// A contest with a station call and no Rx frequency still decodes what is not in the AP list (#818: it decoded the list
/// only, 0 of 4 here).
#[test]
fn a_contest_without_an_rx_frequency_still_scans() {
    let mut p = params(QsoProgress::Calling, ApMode::Full).contest(Contest::GridExchange);
    p.rx_freq_hz = None;
    assert_eq!(hits(&p, ("CQ", "JA1XYZ", "PM95"), 3.0), SEEDS as usize);
    for seed in 0..8 {
        let got = Decoder::<Q65d60>::new(p.clone())
            .decode(&SlotInput::i16(&d60_slot(None, 20.0, seed)).period(0))
            .rows;
        assert!(got.is_empty(), "seed {seed}: {}", got.len());
    }
}
