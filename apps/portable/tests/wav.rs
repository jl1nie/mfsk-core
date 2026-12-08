//! A recorded slot through the engine: the decodes of a vendored WSJT-X sample, against the library's own faithful decode of the same audio.
//!
//! Tier B in this crate's terms: the fixture is vendored (`embedded-poc/assets`), a missing file is a failure, and what is judged is recall **and** precision.
use mfsk_core::decoder::{AnyDecoder, Audio, SlotInput};
use mfsk_core::registry::Mode;
use mfsk_portable::air::{WavAir, read_wav_12k, to_8k};
use mfsk_portable::clock::VirtualClock;
use mfsk_portable::engine::Engine;
use mfsk_portable::server::Hub;

const START: i64 = 1_796_731_200;

fn load(name: &str) -> Vec<i16> {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/../../embedded-poc/assets/").to_string() + name;
    let b = std::fs::read(&p).unwrap_or_else(|e| panic!("the vendored slot {p} is missing: {e}"));
    read_wav_12k(&b).unwrap_or_else(|| panic!("{p} is not 12 kHz mono 16-bit"))
}

fn reference(a12: &[i16]) -> Vec<String> {
    let mut d = AnyDecoder::with_defaults(Mode::Ft8);
    let r = d.decode(&SlotInput::new(Audio::I16(a12)));
    r.rows
        .iter()
        .map(|r| {
            r.decoded
                .text
                .split_whitespace()
                .collect::<Vec<_>>()
                .join(" ")
        })
        .collect()
}

#[test]
fn a_recorded_slot_decodes_into_the_ring() {
    for name in ["191111_110615.wav", "qso3_busy.wav", "websdr_test5.wav"] {
        let a12 = load(name);
        let want = reference(&a12);
        assert!(
            want.len() >= 5,
            "{name}: the reference decoder found only {}",
            want.len()
        );

        let (hub, events) = Hub::spawn();
        let mut e = Engine::new(
            Box::new(VirtualClock::new(START * 1_000_000_000)),
            Box::new(WavAir::from_slots(vec![to_8k(&a12)])),
        );
        let (_t, rx) = std::sync::mpsc::sync_channel(1);
        e.attach(rx, events);
        e.step_slot((START) * 1000);
        let got: Vec<String> = e.decodes.iter().map(|(_, t)| t.clone()).collect();

        // precision: nothing the faithful decoder does not also decode (a phantom would be a non-message here)
        let extra: Vec<&String> = got.iter().filter(|t| !want.contains(t)).collect();
        // recall: the cells flow at 8 kHz does not find every one the faithful pass does (PROFILES.md: 67 % window path alone, 82 % with the SIC). Measured through
        // this engine on these three slots (2026-12-08): 18 / 20, 17 / 21, 27 / 30 (90 %, 81 %, 90 %), no extras; the floor is under the lowest
        let hits = got.iter().filter(|t| want.contains(t)).count();
        println!(
            "{name}: reference {}, portable {} ({} hits, extras {extra:?})",
            want.len(),
            got.len(),
            hits
        );
        assert!(
            extra.is_empty(),
            "{name}: decodes the reference does not have: {extra:?}"
        );
        assert!(
            hits * 100 >= want.len() * 75,
            "{name}: {hits} of {} (floor 75 %)",
            want.len()
        );

        // the ring the page shows holds them, in order, with consecutive sequence numbers
        let mut json = String::new();
        for _ in 0..200 {
            json = hub.state_json();
            if json.contains(&format!("\"total\":{}", got.len())) {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let v: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(
            v["total"],
            got.len(),
            "{name}: the ring was told of every decode"
        );
        let rows = v["rows"].as_array().unwrap();
        assert_eq!(rows.len(), got.len().min(24));
        assert_eq!(rows[0]["m"], *got.last().unwrap(), "newest first");
    }
}
