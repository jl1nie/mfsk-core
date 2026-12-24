//! Shared by the real-time tests over the mock IC-705 (`icom_mock.rs`, `dt_trim.rs`).
#![allow(dead_code)]
use std::time::{Duration, Instant};

use mfsk_core::decoder::{AnyDecoder, Audio, SlotInput};
use mfsk_core::registry::Mode;
use mfsk_portable::air::read_wav_12k;
use mfsk_portable::clock::UtcClock;
use mfsk_portable::engine::Engine;
use mfsk_portable::icomnet::{self, Config};
use mfsk_portable::mockradio::MockRadio;
use mfsk_portable::radio::RadioAir;

pub fn engine_over_the_network(mock: &MockRadio) -> Engine {
    engine_over_the_network_with(mock, true)
}

/// `gps`: the radio's GPS is asked for the time while the engine runs.
pub fn engine_over_the_network_with(mock: &MockRadio, gps: bool) -> Engine {
    let parts =
        icomnet::connect(Config::new(&mock.addr.to_string(), "user", "secret").unwrap()).unwrap();
    // up once the radio's audio flows
    let t = Instant::now();
    while !parts.health.up.load(std::sync::atomic::Ordering::Relaxed) {
        assert!(
            t.elapsed() < Duration::from_secs(20),
            "no stream: {}",
            parts.health.last.lock().unwrap()
        );
        std::thread::sleep(Duration::from_millis(50));
    }
    let air = RadioAir::new(
        "ic705",
        Box::new(parts.audio_in),
        Box::new(parts.audio_out),
        Box::new(parts.cat),
    )
    .unwrap()
    .with_gps(gps, 0);
    Engine::new(Box::new(UtcClock), Box::new(air))
}

pub fn next_boundary(period_ms: i64, lead_ms: i64) -> i64 {
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_millis() as i64;
    (now + lead_ms).div_euclid(period_ms) * period_ms + period_ms
}

pub fn load(name: &str) -> Vec<i16> {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/../../embedded-poc/assets/").to_string() + name;
    let b = std::fs::read(&p).unwrap_or_else(|e| panic!("the vendored slot {p} is missing: {e}"));
    read_wav_12k(&b).unwrap_or_else(|| panic!("{p} is not 12 kHz mono 16-bit"))
}

/// The faithful decode of a 12 kHz slot: (text, DT).
pub fn reference(a12: &[i16]) -> Vec<(String, f32)> {
    let mut d = AnyDecoder::with_defaults(Mode::Ft8);
    let r = d.decode(&SlotInput::new(Audio::I16(a12)));
    r.rows
        .iter()
        .map(|r| {
            (
                r.decoded
                    .text
                    .split_whitespace()
                    .collect::<Vec<_>>()
                    .join(" "),
                r.decoded.dt_sec,
            )
        })
        .collect()
}
