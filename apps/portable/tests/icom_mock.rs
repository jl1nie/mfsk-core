//! The network path end to end, against a mock IC-705 (`mockradio`): the client (`icomnet` + `RadioAir` + the engine) logs in over UDP, reads the radio's audio in real time
//! against the UTC clock, decodes it, and transmits through the radio's audio stream and CI-V PTT; the mock decodes what the radio would have sent out and answers as a far
//! station through the same stream.
//!
//! **These run in real time** (a slot is 15 s of FT8, 7.5 s of FT4): the point is the timing of the path, so nothing is virtual. What they assert is content, not speed: what
//! was decoded, that a transmission was heard by the library with a DT near 0, that the QSO was logged. The mock is written from the Pico client's reading of the protocol,
//! so this shows the client's plumbing and timing, not that an IC-705 agrees.
use std::time::{Duration, Instant};

use mfsk_core::decoder::{AnyDecoder, Audio, SlotInput};
use mfsk_core::registry::Mode;
use mfsk_portable::air::{Far, Proto, SimAir, WavAir, read_wav_12k, to_8k};
use mfsk_portable::clock::PacedClock;
use mfsk_portable::engine::Engine;
use mfsk_portable::icomnet::{self, Config};
use mfsk_portable::mockradio::{MockRadio, World};
use mfsk_portable::radio::RadioAir;

fn engine_over_the_network(mock: &MockRadio) -> Engine {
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
    .unwrap();
    Engine::new(Box::new(PacedClock::utc(1.0)), Box::new(air))
}

fn next_boundary(period_ms: i64, lead_ms: i64) -> i64 {
    let now = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_millis() as i64;
    (now + lead_ms).div_euclid(period_ms) * period_ms + period_ms
}

fn load(name: &str) -> Vec<i16> {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/../../embedded-poc/assets/").to_string() + name;
    let b = std::fs::read(&p).unwrap_or_else(|e| panic!("the vendored slot {p} is missing: {e}"));
    read_wav_12k(&b).unwrap_or_else(|| panic!("{p} is not 12 kHz mono 16-bit"))
}

/// The faithful decode of a 12 kHz slot: (text, DT).
fn reference(a12: &[i16]) -> Vec<(String, f32)> {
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

/// A recorded slot streamed by the radio in real time over the network path, decoded by the engine: against the library's own decode of the same audio.
#[test]
#[ignore = "real time: about 25 s"]
fn a_recorded_slot_streamed_over_the_network_decodes() {
    let a12 = load("191111_110615.wav");
    let want = reference(&a12);
    let world = World {
        air: Box::new(WavAir::from_slots(vec![to_8k(&a12)])),
        proto: Proto::Ft8,
    };
    let mock = MockRadio::start_with_world("user", "secret", world);
    let mut e = engine_over_the_network(&mock);
    let start = next_boundary(15_000, 2_000);
    e.run(start, Some(1));
    let got: Vec<String> = e.decodes.iter().map(|(_, t)| t.clone()).collect();
    let texts: Vec<&String> = want.iter().map(|(t, _)| t).collect();
    let hits = got.iter().filter(|t| texts.contains(t)).count();
    let extra: Vec<&String> = got.iter().filter(|t| !texts.contains(t)).collect();
    // the timing of the path: each message's DT against the faithful decode of the same recording (the stream's sample clock put the slot's first sample where the recording has it)
    let mut off: Vec<f32> = got
        .iter()
        .zip(&e.decode_dt)
        .filter_map(|(t, dt)| {
            want.iter()
                .find(|(w, _)| w == t)
                .map(|(_, wdt)| (dt - wdt).abs())
        })
        .collect();
    off.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let median = off.get(off.len() / 2).copied().unwrap_or(f32::NAN);
    println!(
        "network: reference {}, decoded {} ({hits} hits, extras {extra:?}), DT off median {median:.3} s, max {:.3} s",
        want.len(),
        got.len(),
        off.last().copied().unwrap_or(f32::NAN)
    );
    assert!(
        extra.is_empty(),
        "decodes the reference does not have: {extra:?}"
    );
    // the same slot fed to the engine directly decodes 18 of 20 (`tests/wav.rs`'s measurement for the cells flow at 8 kHz): the network path may not lose more than a couple
    assert!(hits * 100 >= want.len() * 75, "{hits} of {}", want.len());
    assert!(
        median < 0.1,
        "the stream's slot is off the recording's by {median} s"
    );
}

/// A whole QSO over the network path, FT4 (7.5 s slots): we call CQ, the far station (the mock radio's world) answers **through the radio's audio stream**, we answer it through
/// the radio's transmit stream and CI-V PTT, the mock decodes what the radio would have sent and the far station hears that text, and so on to RR73 and the log. Real time:
/// every slot is waited for.
#[test]
#[ignore = "real time: about 1 minute"]
fn a_qso_runs_over_the_network_path_to_the_log() {
    let world = World {
        air: Box::new(SimAir::new(
            1,
            -10.0,
            Far::hunter("W1AW", "FN31", 0, 1_000.0),
        )),
        proto: Proto::Ft4,
    };
    let mock = MockRadio::start_with_world("user", "secret", world);
    let mut e = engine_over_the_network(&mock);
    for l in ["proto ft4", "me JL1NIE/P PM95", "cq 1", "arm 40"] {
        e.command(l).unwrap_or_else(|err| panic!("{l}: {err}"));
    }
    let mut slot = next_boundary(7_500, 2_000);
    let t = Instant::now();
    for _ in 0..16 {
        e.step_slot(slot);
        slot += 7_500;
        // logged when RR73 is decided; the frame goes out in its slot, which is waited for
        if e.logged.iter().any(|l| l.sent)
            && e.tx_log.last().is_some_and(|t| t.text.ends_with("RR73"))
        {
            break;
        }
    }
    // the last frame is decoded and handed to the far station at the end of its slot, a moment after the engine's step returned
    let t0 = Instant::now();
    while mock.st.lock().unwrap().heard.len() < e.tx_log.len()
        && t0.elapsed() < Duration::from_secs(5)
    {
        std::thread::sleep(Duration::from_millis(50));
    }
    let heard = mock.st.lock().unwrap().heard.clone();
    println!(
        "QSO in {:.0} s; we sent {:?}",
        t.elapsed().as_secs_f64(),
        e.tx_log.iter().map(|t| t.text.as_str()).collect::<Vec<_>>()
    );
    for h in &heard {
        println!(
            "  on the air in slot {}: {:?} DT {:?}",
            h.slot_ms, h.text, h.dt
        );
    }
    assert_eq!(
        e.logged.len(),
        1,
        "no QSO logged; the radio heard {heard:?}"
    );
    assert_eq!(e.logged[0].rec.call.as_str(), "W1AW");
    // every frame we keyed was decoded by the library from the radio's side with the text we meant, and starts where an FT4 frame does (DT near 0)
    assert_eq!(heard.len(), e.tx_log.len(), "{heard:?}");
    for (h, t) in heard.iter().zip(&e.tx_log) {
        assert_eq!(h.text.as_deref(), Some(t.text.as_str()), "{h:?}");
        // against the decoder's own zero for an exactly placed FT4 frame (+0.048 s, `mockradio`'s test): measured +0.035 s late (the transmit queue's 0-40 ms)
        let late = h.dt.unwrap() - 0.048;
        assert!(late.abs() < 0.1, "our frame is {late} s off its slot");
    }
    // the CI-V stream keyed and unkeyed the radio once per frame (and unkeyed first, at the start of the session)
    let cmds = mock.st.lock().unwrap().civ_cmds.clone();
    let on = cmds.iter().filter(|c| c[..] == [0x1c, 0x00, 0x01]).count();
    assert_eq!(on, e.tx_log.len(), "{cmds:?}");
    assert_eq!(cmds[0], [0x1c, 0x00, 0x00]);
    assert!(!mock.st.lock().unwrap().ptt, "the radio is left unkeyed");
}
