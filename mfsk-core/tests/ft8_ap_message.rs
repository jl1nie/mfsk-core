//! `ApHint::with_message` (crate-internal: `__internal::ap::with_message`) through the public decoder: a message that carries a hashed call decodes,
//! and its `<CALL>` reads as the call once the decoder has been told the call (`learn_callsign`),
//! `<...>` before.
//!
//! The hash is 12 or 22 bits of the call. The hint locks those bits from the text it is given, so it
//! needs no table to decode; the table is only what turns the bits back into a call for the row.
#![cfg(feature = "fft-rustfft")]

use mfsk_core::Mode;
use mfsk_core::decoder::{DecodeParams, Decoder, Ft8Extras, SlotInput};
use mfsk_core::encoder::{TxAudio, encode};
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::ap::ApHint;

struct Rng(u64);
impl Rng {
    fn gauss(&mut self) -> f64 {
        let mut u = || {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let (u1, u2) = (u(), u());
        (-2.0 * u1.ln()).sqrt() * (2.0 * core::f64::consts::PI * u2).cos()
    }
}

/// A 15 s slot with `text` at 1500 Hz and `snr_db` (in 2500 Hz) on white noise (sigma 1000).
fn slot(text: &str, snr_db: f64, seed: u64) -> Vec<i16> {
    let sigma = 1000.0f64;
    let a = (2.0 * sigma * sigma * 2500.0 / 6000.0 * 10f64.powf(snr_db / 10.0)).sqrt();
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let mut audio: Vec<f64> = (0..15 * 12_000).map(|_| sigma * rng.gauss()).collect();
    let tx = encode(Mode::Ft8, text).unwrap();
    let wave = tx.synthesize_i16(&TxAudio::new(12_000, 1500.0), 20_000);
    for (i, &s) in wave.iter().enumerate().take(audio.len() - 6_000) {
        audio[6_000 + i] += s as f64 * a / 20_000.0;
    }
    audio
        .iter()
        .map(|&v| v.round().clamp(-32768.0, 32767.0) as i16)
        .collect()
}

/// The text of the rows that decoded `sent` (compared as the bits: `sent`'s own unpack, hash and
/// all), with a decoder that was told `learn` first.
fn rows_of(audio: &[i16], hint: Option<&ApHint>, learn: &[&str]) -> Vec<String> {
    let mut extras = Ft8Extras::default();
    extras.ap_hint = hint.cloned();
    let mut d = Decoder::<Ft8>::new(DecodeParams::for_band((200.0, 3_000.0)).rx_freq(1500.0))
        .with_extras(extras);
    for c in learn {
        d.learn_callsign(c);
    }
    d.decode(&SlotInput::i16(audio))
        .rows
        .into_iter()
        .map(|r| r.decoded.text)
        .collect()
}

/// `(sent, hint, the hashed call, the row before the decoder knows it, the row after)`: the DX
/// call hashed (type 4), and our own non-standard call hashed in the DX's reply (type 1, the
/// report unknown to the hint).
const CASES: [(&str, &str, &str, &str, &str); 2] = [
    (
        "JA1ABC/1 <K1ABC> RR73",
        "JA1ABC/1 <K1ABC> RR73",
        "K1ABC",
        "JA1ABC/1 <...> RR73",
        "JA1ABC/1 <K1ABC> RR73",
    ),
    (
        "<JA1ABC/1> K1ABC -10",
        "<JA1ABC/1> K1ABC ???",
        "JA1ABC/1",
        "<...> K1ABC -10",
        "<JA1ABC/1> K1ABC -10",
    ),
];

/// A weak message with a hashed call, under the level the blind passes decode, with the hint:
/// - decodes, with `<...>` for the hashed call while the decoder does not know it;
/// - reads `<CALL>` once it has been told the call.
///
/// **Fails if** the row is lost when its text has a hashed call (a validator or a table that
/// needs the call to accept the bits), or the table is not consulted for a pass-13 row.
#[test]
fn a_hashed_call_decodes_and_resolves_once_learned() {
    for (sent, expect, call, before, after) in CASES {
        let hint = mfsk_core::__internal::ap::with_message(ApHint::new(), expect).unwrap();
        let (mut blind, mut unknown, mut known) = (0, 0, 0);
        let mut seen = Vec::new();
        for seed in 1..=8u64 {
            let audio = slot(sent, -23.0, seed);
            blind += rows_of(&audio, None, &[]).iter().any(|t| t == before) as u32;
            let rows = rows_of(&audio, Some(&hint), &[]);
            unknown += rows.iter().any(|t| t == before) as u32;
            let rows = rows_of(&audio, Some(&hint), &[call]);
            known += rows.iter().any(|t| t == after) as u32;
            seen.extend(rows);
        }
        assert!(
            blind <= 1,
            "{sent}: {blind}/8 decode with no hint at -23 dB: not weak enough"
        );
        assert!(
            unknown >= 5,
            "{sent}: {unknown}/8 decode as {before:?}; rows: {seen:?}"
        );
        assert!(
            known >= 5,
            "{sent}: {known}/8 read {after:?} once told {call}; rows: {seen:?}"
        );
    }
}
