//! The precision guard of WSJT-X v3.3.0-beta11's fifth demodulation trial (the seven-symbol fading likelihood, #767 A2) **through this crate's default extras**: its own OSD
//! and float RMS gate, with a callsign table that holds the calls an OSD codeword may be accepted for. The trial hands the OSD and Fano one more set of soft symbols for every
//! candidate that fails the first four, so this is where a wrong codeword would get in. Deterministic (the integer noise of `tests/common/wspr_t3.rs`):
//!
//! - six noise-only slots decode **nothing**;
//! - the `fade` recording (`K1ABC FN42 37` under a slow random amplitude envelope, near -31 dB) decodes **exactly that message, once**, and nothing else. (Through these extras the
//!   OSD finds it with or without the fifth trial: **this guards precision, not the wiring**; the wiring is `wsprd_beta6_parity`'s `fade` case, where beta6's four trials do not decode
//!   it and beta11's five do.)
//!
//! Measured when the trial was ported (`docs/notes/WSJTX_BETA11_PORT.md`): through these extras 200 faded recordings gave 176 decodes of the message and 0 other lines, 60 noise-only
//! slots gave 0. **Fails if** a decode appears in noise, or the message is found twice or with a neighbour.

use mfsk_core::Wspr;
use mfsk_core::decoder::{DecodeParams, Decoder, SlotInput};
use mfsk_core::msg::WsprMessage;
use mfsk_core::wspr::WsprResult;

#[allow(dead_code)]
#[path = "common/wspr_t3.rs"]
mod wspr_t3;

fn decode(audio: &[i16]) -> Vec<WsprResult> {
    let mut d = Decoder::<Wspr>::new(DecodeParams::for_band((1400.0, 1620.0)));
    for (callsign, grid, power_dbm) in [
        ("K1ABC", "FN42", 37),
        ("W1AW", "FN31", 30),
        ("JA1ZZZ", "PM95", 20),
    ] {
        d.state_mut().table_mut().record(&WsprMessage::Type1 {
            callsign: callsign.into(),
            grid: grid.into(),
            power_dbm,
        });
    }
    d.decode(&SlotInput::i16(audio))
        .rows
        .into_iter()
        .map(|r| r.native)
        .collect()
}

#[test]
fn noise_only_slots_decode_nothing() {
    for seed in 1..=6 {
        let got = decode(&wspr_t3::build_noise(seed));
        assert!(got.is_empty(), "noise slot {seed}: {} decodes", got.len());
    }
}

#[test]
fn the_faded_recording_decodes_its_message_once_and_nothing_else() {
    let got = decode(&wspr_t3::build_fade(1, 75.0));
    let texts: Vec<String> = got.iter().map(|r| format!("{:?}", r.message)).collect();
    assert_eq!(got.len(), 1, "decodes: {texts:?}");
    assert!(
        matches!(&got[0].message, WsprMessage::Type1 { callsign, grid, power_dbm } if callsign == "K1ABC" && grid == "FN42" && *power_dbm == 37),
        "decoded {texts:?}"
    );
}
