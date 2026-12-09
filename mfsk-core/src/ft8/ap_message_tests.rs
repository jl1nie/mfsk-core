//! `ApHint::with_message` through the FT8 decoder (pass 13): the recall it adds for a station whose
//! call a transmitter sends as a type 4 message, and the QSO frequency it is tied to. The false
//! decodes it must not make are guarded in `tests/ft8_ap_osd_false_accept.rs` (the `messages` condition
//! of `ft8_noise_slots_decode_nothing` and `ft8_ap_noise_slots_measure`).
#![cfg(test)]

use crate::ft8::Ft8;
use crate::msg::ap::ApHint;
use crate::msg::decode_request::DecodeRequest;
use crate::msg::wsjt77::Pack77Options;
use crate::msg::wsjt77::pack77_message;

struct Rng(u64);
impl Rng {
    fn unif(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    fn gauss(&mut self) -> f64 {
        let (u1, u2) = (self.unif(), self.unif());
        (-2.0 * u1.ln()).sqrt() * (2.0 * core::f64::consts::PI * u2).cos()
    }
}

const RATE: usize = 12_000;

/// One 15 s slot: `text` at `freq` Hz and `snr_db` (in 2500 Hz) on white Gaussian noise, or noise
/// only when `text` is `None`.
fn slot(text: Option<&str>, freq: f32, snr_db: f32, seed: u64) -> Vec<i16> {
    // Noise sigma 1000 LSB over the 6 kHz band; a sinusoid of amplitude `a` has power a^2/2.
    let sigma = 1000.0f64;
    let noise_in_2500 = sigma * sigma * 2500.0 / 6000.0;
    let a = (2.0 * noise_in_2500 * 10f64.powf(snr_db as f64 / 10.0)).sqrt();
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let mut audio: Vec<f64> = (0..15 * RATE).map(|_| sigma * rng.gauss()).collect();
    if let Some(text) = text {
        let m77 = pack77_message(text, &Pack77Options::new()).unwrap().bits;
        let tones = crate::engine::tx::message_to_tones::<Ft8>(&m77);
        let wave = crate::engine::tx::synthesize_i16::<Ft8>(&tones, RATE as u32, freq, 20_000);
        let off = RATE / 2;
        for (i, &s) in wave.iter().enumerate().take(audio.len() - off) {
            audio[off + i] += s as f64 * a / 20_000.0;
        }
    }
    audio
        .iter()
        .map(|&v| v.round().clamp(-32768.0, 32767.0) as i16)
        .collect()
}

/// Rows of a decode at `rx` Hz: `(pass, message77)`.
fn decode(audio: &[i16], hint: Option<&ApHint>, rx: f32) -> Vec<(u8, [u8; 77])> {
    let mut req = DecodeRequest::<Ft8>::new(audio, 200.0, 2800.0, 1.0, 50).freq_hint(rx);
    if let Some(h) = hint {
        req = req.ap_hint(h);
    }
    req.decode()
        .results
        .iter()
        .map(|r| (r.pass, *r.message77()))
        .collect()
}

/// `(sent, expected, snr)`: a hint with the whole message (type 4), with the report unknown (a
/// type 1 message whose MyCall is a hash: `ft8apsetvar.f90`'s iaptype 41) and with the first call
/// unknown (iaptype 35 / 36).
const CASES: [(&str, &str, f32, u32, u32); 3] = [
    (
        "JA1ABC/1 <K1ABC> RR73",
        "JA1ABC/1 <K1ABC> RR73",
        -23.0,
        7,
        1,
    ),
    ("<JA1ABC/1> K1ABC -10", "<JA1ABC/1> K1ABC ???", -22.0, 6, 1),
    ("K1ABC JA9XYZ RR73", "??? JA9XYZ RR73", -22.0, 3, 1),
];

/// The recall pass 13 adds: below what the blind passes decode, the hinted message comes out, and
/// by pass 13. Measured over eight seeds (white noise, signal at 1500 Hz, `freq_hint` 1500 Hz);
/// the thresholds leave a margin for f32 differences between machines.
///
/// **Fails if** the pass does not run (`with` falls to `plain`), is dropped by the validator (a
/// locked-bit check that rejects its own message), or locks the wrong bits.
#[test]
fn a_message_hint_decodes_below_the_blind_passes() {
    for (sent, expect, snr, min_with, max_plain) in CASES {
        let m77 = pack77_message(sent, &Pack77Options::new()).unwrap().bits;
        let hint = ApHint::new().with_message(expect).unwrap();
        let (mut plain, mut with, mut by13) = (0, 0, 0);
        for seed in 1..=8u64 {
            let audio = slot(Some(sent), 1500.0, snr, seed);
            plain += decode(&audio, None, 1500.0).iter().any(|r| r.1 == m77) as u32;
            let rows = decode(&audio, Some(&hint), 1500.0);
            with += rows.iter().any(|r| r.1 == m77) as u32;
            by13 += rows.iter().any(|r| r.1 == m77 && r.0 == 13) as u32;
        }
        assert!(
            plain <= max_plain,
            "{sent}: {plain}/8 decode with no hint at {snr} dB"
        );
        assert!(
            with >= min_with,
            "{sent}: {with}/8 decode with the hint at {snr} dB"
        );
        assert!(
            by13 >= with.saturating_sub(max_plain),
            "{sent}: {by13} of {with} came by pass 13"
        );
    }
}

/// A lock of more than 32 bits is tried near the QSO frequency only (`napwid`, as every heavy
/// hypothesis is, and the 48-bit tail form too): the same slot, with `freq_hint` 500 Hz away, gets
/// nothing from pass 13. The 77-bit form and the 48-bit tail form (`??? DxCall RR73`), which the
/// generic 55-bit rule alone would let run band-wide.
///
/// **Fails if** pass 13 ignores the frequency gate.
#[test]
fn a_message_hint_is_tied_to_the_qso_frequency() {
    for (sent, expect, min_near) in [
        ("JA1ABC/1 <K1ABC> RR73", "JA1ABC/1 <K1ABC> RR73", 7),
        ("K1ABC JA9XYZ RR73", "??? JA9XYZ RR73", 2),
    ] {
        let m77 = pack77_message(sent, &Pack77Options::new()).unwrap().bits;
        let hint = ApHint::new().with_message(expect).unwrap();
        let (mut near, mut far) = (0, 0);
        for seed in 1..=8u64 {
            let audio = slot(Some(sent), 1500.0, -23.0, seed);
            near += decode(&audio, Some(&hint), 1500.0)
                .iter()
                .any(|r| r.0 == 13 && r.1 == m77) as u32;
            far += decode(&audio, Some(&hint), 1000.0)
                .iter()
                .any(|r| r.0 == 13) as u32;
        }
        assert!(
            near >= min_near,
            "{sent}: {near}/8 by pass 13 at the QSO frequency"
        );
        assert_eq!(
            far, 0,
            "{sent}: pass 13 ran {far} times 500 Hz from the QSO frequency"
        );
    }
}

/// `(call1, call2, sent, snr)`: a hint made of calls only, where a call is `/P` (type 2: the flag
/// and the message type) or a hash (`/1`: `hashed_passes`), against the same slot with no hint.
const CALL_CASES: [(&str, &str, &str, f32); 4] = [
    ("JA1ABC/P", "K1ABC", "JA1ABC/P K1ABC -10", -22.0),
    ("K1ABC", "JA1ABC/P", "K1ABC JA1ABC/P -10", -22.0),
    ("JA1ABC/1", "K1ABC", "<JA1ABC/1> K1ABC -10", -22.0),
    ("JA1ABC/1", "K1ABC", "JA1ABC/1 <K1ABC> RR73", -23.0),
];

/// **Fails if** the suffix flag / type 2 lock, the hashed passes or their pass-5/8/9-11 ids are wrong:
/// measured at 8 seeds, none 0-1 / 8, hint 7-8 / 8.
#[test]
fn calls_with_a_suffix_or_a_hash_lock_the_message() {
    for (c1, c2, sent, snr) in CALL_CASES {
        let want = pack77_message(sent, &Pack77Options::new()).unwrap().bits;
        let hint = ApHint::new().with_call1(c1).with_call2(c2);
        let (mut plain, mut with) = (0, 0);
        for seed in 1..=8u64 {
            let audio = slot(Some(sent), 1500.0, snr, seed);
            plain += decode(&audio, None, 1500.0).iter().any(|r| r.1 == want) as u32;
            with += decode(&audio, Some(&hint), 1500.0)
                .iter()
                .any(|r| r.1 == want) as u32;
        }
        assert!(
            plain <= 2,
            "{sent}: {plain}/8 without a hint, not a weak signal"
        );
        assert!(with >= 6, "{sent}: {with}/8 with {c1} {c2}");
    }
}
