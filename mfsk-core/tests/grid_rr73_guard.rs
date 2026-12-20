//! Precision guard for `grid_rr73` (#781): the a-priori pass 13 (`... RR73` with RR73 as the
//! grid 32373) must not invent a message, in FT8, FT4 and FST4. A wrong hint pair is locked
//! at the frequency of the signal, with the switch off and on, on the same slots:
//!
//! - pure noise: the results with the switch on are the results with it off, and none is
//!   pass 13 (FT4 and FST4 are decoded with `sync_min` 0.2 and 100 candidates, because at
//!   their defaults almost no noise candidate reaches the a-priori rung; FST4 gives phantoms
//!   in noise with the switch off too, so the property is "no more", not "none");
//! - a slot that holds a message, FT8: the message comes out once and nothing else does.
//!
//! Measured 2026-12-20 on larger runs (docs/notes/GRID_RR73_PRECISION.md): no difference in
//! 600 FT8, 600 FT4, 480 + 360 + 240 FST4 noise slots, nor in 1 120 corpus files.
#![cfg(feature = "fft-rustfft")]

use mfsk_core::__internal::msg::decode_request::DecodeRequest;
use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::fst4::Fst4s15;
use mfsk_core::ft4::Ft4;
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::ap::ApHint;
use mfsk_core::msg::wsjt77::unpack77;

const GRID_RR73_PASS: u8 = 13;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn gauss(&mut self) -> f64 {
        let u1 = ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64;
        let u2 = (self.next() >> 11) as f64 / (1u64 << 53) as f64;
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }
}

/// `seconds` of white Gaussian noise, sigma 1000, from `seed`.
fn noise(seconds: f32, seed: u64) -> Vec<i16> {
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15 ^ seed.wrapping_mul(0x1234_5679));
    (0..(seconds * 12_000.0) as usize)
        .map(|_| (1000.0 * rng.gauss()).clamp(-32000.0, 32000.0) as i16)
        .collect()
}

fn hints() -> (ApHint, ApHint) {
    let off = ApHint::new().with_call1("K1ABC").with_call2("W9XYZ");
    let on = off.clone().with_grid_rr73(true);
    (off, on)
}

fn texts(r: &[DecodeResult]) -> Vec<(u8, String)> {
    r.iter()
        .map(|r| (r.pass, unpack77(r.message77()).unwrap_or_default()))
        .collect()
}

/// Off and on over the same noise slots decode the same, and nothing is pass 13.
fn same_in_noise(
    label: &str,
    slots: u64,
    seconds: f32,
    decode: impl Fn(&[i16], &ApHint) -> Vec<DecodeResult> + Sync,
) {
    let (off, on) = hints();
    let threads = 4u64;
    std::thread::scope(|s| {
        let hs: Vec<_> = (0..threads)
            .map(|t| {
                let (off, on, decode) = (&off, &on, &decode);
                s.spawn(move || {
                    for k in (t..slots).step_by(threads as usize) {
                        let audio = noise(seconds, 5000 + k);
                        let a = texts(&decode(&audio, off));
                        let b = texts(&decode(&audio, on));
                        assert_eq!(
                            a, b,
                            "{label}, noise slot {k}: the switch changed the results"
                        );
                        assert!(
                            b.iter().all(|r| r.0 != GRID_RR73_PASS),
                            "{label}, noise slot {k}: pass 13 decoded {b:?}"
                        );
                    }
                })
            })
            .collect();
        for h in hs {
            h.join().unwrap();
        }
    });
}

#[test]
fn grid_rr73_adds_nothing_in_ft8_noise() {
    same_in_noise("FT8", 40, 15.0, |a, h| {
        DecodeRequest::<Ft8>::new(a, 100.0, 3000.0, 0.8, 50)
            .ap_hint(h)
            .freq_hint(1500.0)
            .decode()
            .results
    });
}

#[test]
fn grid_rr73_adds_nothing_in_ft4_noise() {
    same_in_noise("FT4", 60, 7.5, |a, h| {
        DecodeRequest::<Ft4>::new(a, 300.0, 2700.0, 0.2, 100)
            .ap_hint(h)
            .freq_hint(1500.0)
            .decode()
            .results
    });
}

#[test]
fn grid_rr73_adds_nothing_in_fst4_noise() {
    same_in_noise("FST4-15", 24, 15.0, |a, h| {
        DecodeRequest::<Fst4s15>::new(a, 300.0, 2700.0, 0.2, 100)
            .ap_hint(h)
            .freq_hint(1500.0)
            .decode()
            .results
    });
}

/// A slot that holds `CQ JL1NIE PM95` (not the pair of the hint): with the switch on it is
/// decoded as it is without, once, and no other message comes out.
#[test]
fn grid_rr73_adds_nothing_beside_a_signal() {
    const AMP: i16 = 100;
    let m77 = mfsk_core::msg::wsjt77::pack77("CQ", "JL1NIE", "PM95").unwrap();
    let tones = mfsk_core::engine::tx::message_to_tones::<Ft8>(&m77);
    let pcm = mfsk_core::engine::tx::synthesize_i16::<Ft8>(&tones, 12_000, 1500.0, AMP);
    let (off, on) = hints();
    for seed in 0..4u64 {
        // -15 dB in 2500 Hz: signal power AMP^2/2 against noise in 2500 of the 6000 Hz.
        let sigma = (f64::from(AMP).powi(2) / 2.0 / (10f64.powf(-1.5) * 2500.0 / 6000.0)).sqrt();
        let mut rng = Rng(0xABCD ^ seed);
        let mut audio = vec![0f64; 180_000];
        for (a, &p) in audio[6_000..].iter_mut().zip(pcm.iter()) {
            *a = f64::from(p);
        }
        let audio: Vec<i16> = audio
            .iter()
            .map(|&a| (a + sigma * rng.gauss()).round().clamp(-32768.0, 32767.0) as i16)
            .collect();
        let run = |h: &ApHint| {
            texts(
                &DecodeRequest::<Ft8>::new(&audio, 100.0, 3000.0, 0.8, 50)
                    .ap_hint(h)
                    .freq_hint(1500.0)
                    .decode()
                    .results,
            )
        };
        let (a, b) = (run(&off), run(&on));
        assert_eq!(a, b, "seed {seed}: the switch changed the results");
        assert!(
            b.iter().all(|r| r.1 == "CQ JL1NIE PM95"),
            "seed {seed}: {b:?}"
        );
    }
}
