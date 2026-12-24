//! `Decoder<P>`'s QSO-context AP with a nonstandard MyCall or a `/R` DxCall, as `ft8apset.f90` packs them (#819).

#![cfg(all(feature = "ft8", feature = "ft4"))]

#[allow(dead_code)]
mod common;

use common::channel::AwgnChannel;
use mfsk_core::decoder::{ApMode, Contest, DecodeParams, Decoder, QsoProgress, SlotInput};
use mfsk_core::{Ft8, Mode, encoder};

const SEEDS: u64 = 16;

fn ft8_slot(text: Option<&str>, sigma: f32, seed: u64) -> Vec<i16> {
    let mut slot = vec![0.0f32; 6_000];
    if let Some(text) = text {
        let tx = encoder::encode(Mode::Ft8, text).unwrap();
        slot.extend(tx.synthesize(&encoder::TxAudio::new(12_000, 1500.0)));
    }
    slot.resize(15 * 12_000, 0.0);
    AwgnChannel::new(sigma, seed).apply(&mut slot);
    slot.iter()
        .map(|v| (v * 100.0).clamp(-32_000.0, 32_000.0) as i16)
        .collect()
}

fn decode(params: &DecodeParams, audio: &[i16]) -> Vec<String> {
    Decoder::<Ft8>::new(params.clone())
        .decode(&SlotInput::i16(audio).period(0))
        .rows
        .into_iter()
        .map(|r| r.decoded.text.trim().to_string())
        .collect()
}

fn hits(params: &DecodeParams, text: &str, sigma: f32) -> usize {
    (0..SEEDS)
        .filter(|&s| {
            decode(params, &ft8_slot(Some(text), sigma, s))
                .iter()
                .any(|m| m == text)
        })
        .count()
}

fn params(my: &str, his: &str, ap: ApMode) -> DecodeParams {
    DecodeParams::for_band((200.0, 3000.0))
        .rx_freq(1500.0)
        .station(my, "FN42")
        .qso(his, "", QsoProgress::Replying)
        .ap(ap)
}

// Measured 2026-12-24 at sigma 14, 16 seeds, AP off -> on: hashed MyCall 0 -> 10, `/R` DxCall 0 -> 13.
#[test]
fn a_hashed_mycall_and_a_slash_r_dxcall_get_their_passes() {
    // FT8 keeps a `/R` message only in a contest (`ft8b.f90`), so that case runs in one.
    for (my, his, text, contest) in [
        ("PJ4/K1ABC", "W9XYZ", "<PJ4/K1ABC> W9XYZ -15", Contest::None),
        (
            "K1ABC",
            "W9XYZ/R",
            "K1ABC W9XYZ/R -15",
            Contest::GridExchange,
        ),
    ] {
        let run = |ap| hits(&params(my, his, ap).contest(contest), text, 14.0);
        let (off, full) = (run(ApMode::Off), run(ApMode::Full));
        eprintln!("{text}: off {off}, full {full}");
        assert!(full > off, "{text}: full {full} vs off {off}");
    }
}

#[test]
fn the_hashed_pass_decodes_nothing_in_noise() {
    let p = params("PJ4/K1ABC", "W9XYZ", ApMode::Full);
    for seed in 0..32 {
        let got = decode(&p, &ft8_slot(None, 20.0, seed));
        assert!(got.is_empty(), "seed {seed}: {got:?}");
    }
}
