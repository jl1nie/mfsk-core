//! A radio link that goes and comes back, over the network remote and over USB, against the mock IC-705: seconds, in real time (`soak.rs` is the same for as long as one likes).
#![cfg(target_os = "linux")]
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use mfsk_portable::air::{Air, Proto, WavAir};
use mfsk_portable::audio::{AudioIn, AudioOut, Command};
use mfsk_portable::cat::{Cat, CivSerial, SerialLine};
use mfsk_portable::icomnet::{self, Config};
use mfsk_portable::mockradio::{MockRadio, MockState, MockUsb, World};
use mfsk_portable::radio::RadioAir;

const KEY: [u8; 3] = [0x1c, 0x00, 0x01];

fn until(what: &str, s: u64, mut f: impl FnMut() -> bool) {
    let t = Instant::now();
    while !f() {
        assert!(t.elapsed() < Duration::from_secs(s), "{what}: not in {s} s");
        std::thread::sleep(Duration::from_millis(20));
    }
}

fn keyed(st: &Mutex<MockState>) -> bool {
    st.lock().unwrap().ptt
}

/// The PTT-on that got no answer while the network was down is not sent when it is back: nobody is left who would unkey the radio.
#[test]
fn a_key_asked_for_while_the_network_was_down_is_not_pressed_later() {
    let m = MockRadio::start("user", "secret");
    let mut p =
        icomnet::connect(Config::new(&m.addr.to_string(), "user", "secret").unwrap()).unwrap();
    until("CI-V", 20, || p.cat.dial().is_ok());
    let logins = m.st.lock().unwrap().logins;
    m.set_link(false);
    assert!(p.cat.ptt(true).is_err());
    m.set_link(true);
    // back, whether by the same session or a new one
    until("CI-V again", 90, || p.cat.dial().is_ok());
    std::thread::sleep(Duration::from_secs(2));
    let st = m.st.lock().unwrap();
    println!("logins before {logins}, after {}", st.logins);
    assert!(!st.ptt, "keyed with nobody there");
    assert!(!st.civ_cmds.iter().any(|c| c[..] == KEY), "sent late");
}

struct Usb {
    m: MockUsb,
    dir: PathBuf,
    r: RadioAir,
}

fn usb(tag: &str) -> Usb {
    let dir = std::env::temp_dir().join(format!("mfskp-link-{}-{tag}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let world = World {
        air: Box::new(WavAir::from_slots(vec![vec![3_000; 120_000]])),
        proto: Proto::Ft4,
    };
    let m = MockUsb::start(world, &dir, true, 0);
    m.programs(&dir, env!("CARGO_BIN_EXE_mock_ic705")).unwrap();
    // the arguments the client gives the real programs, to the stand-ins
    let here = |mut c: Command| {
        c.program = dir.join(&c.program).display().to_string();
        c
    };
    let cat = CivSerial::new(SerialLine::tty(m.serial.to_str().unwrap(), 115_200).unwrap());
    let mut r = RadioAir::from_alsa(
        "ic705",
        &here(Command::arecord("card")),
        &here(Command::aplay("card")),
        Box::new(cat),
    )
    .unwrap();
    r.set_proto(Proto::Ft4).unwrap();
    until("the card", 10, || r.link_up());
    Usb { m, dir, r }
}

fn now_ms() -> i64 {
    mfsk_portable::clock::utc_ns() / 1_000_000
}

/// The cable is pulled in the middle of a frame: the page is told, no new frame is taken, and when it is back the radio is unkeyed, heard, and transmits a readable frame again.
#[test]
fn a_cable_pulled_in_the_middle_of_a_frame() {
    let Usb { m, dir, mut r } = usb("pull");
    r.tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
        .unwrap();
    until("the key", 5, || keyed(&m.st));
    std::thread::sleep(Duration::from_secs(1));
    m.pull();
    until("NO LINK", 6, || !r.link_up());
    assert!(
        keyed(&m.st),
        "a radio that cannot be reached cannot be unkeyed"
    );
    let e = r.tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0);
    assert!(
        e.is_err(),
        "a frame was taken for a radio that is not there"
    );
    std::thread::sleep(Duration::from_secs(2));
    m.plug();
    until("unkeyed", 10, || !keyed(&m.st));
    until("the link", 15, || r.link_up());
    // (the mock's first whole slot may not have begun: silence until then)
    until("the radio's audio", 10, || {
        r.chunk(now_ms(), 800).iter().any(|&x| x != 0)
    });
    let n = m.st.lock().unwrap().heard.len();
    let slot = (now_ms() / 7_500 + 1) * 7_500;
    std::thread::sleep(Duration::from_millis((slot - now_ms()) as u64));
    r.tx_start(slot, "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
        .unwrap();
    until("the frame", 20, || {
        m.st.lock().unwrap().heard[n..]
            .iter()
            .any(|h| h.slot_ms == slot)
    });
    let h = m.st.lock().unwrap().heard.last().cloned().unwrap();
    assert_eq!(h.text.as_deref(), Some("CQ JL1NIE PM95"), "{h:?}");
    let _ = std::fs::remove_dir_all(dir);
}

/// The cable pulled and put back again and again, for a moment or for seconds, keyed or not: after each time a frame is heard as it was meant. `LINK_ROUNDS` (20 when not set).
#[test]
#[ignore = "real time: about 15 s a round"]
fn a_cable_pulled_again_and_again() {
    let rounds: usize = std::env::var("LINK_ROUNDS")
        .ok()
        .and_then(|r| r.parse().ok())
        .unwrap_or(20);
    let seed: u64 = std::env::var("LINK_SEED")
        .ok()
        .and_then(|r| r.parse().ok())
        .unwrap_or(1);
    let mut rng = mfsk_portable::air::Rng::new(seed);
    let Usb { m, dir, mut r } = usb(&format!("again-{seed}"));
    let mut bad = vec![];
    for i in 0..rounds {
        let keyed_pull = rng.unit() < 0.5;
        let out_s = 0.05 + 4.0 * rng.unit().powi(2);
        if keyed_pull {
            r.tx_start(now_ms(), "CQ JL1NIE PM95", Proto::Ft4, 1_000.0)
                .unwrap();
            until("the key", 5, || keyed(&m.st));
        }
        std::thread::sleep(Duration::from_secs_f64(2.0 * rng.unit()));
        m.pull();
        std::thread::sleep(Duration::from_secs_f64(out_s));
        m.plug();
        until("unkeyed", 15, || !keyed(&m.st));
        std::thread::sleep(Duration::from_secs(3));
        until("the link", 20, || r.link_up());
        // the slot after next: whatever was running has ended
        let slot = (now_ms() / 7_500 + 2) * 7_500;
        std::thread::sleep(Duration::from_millis((slot - now_ms()) as u64));
        let e = r.tx_start(slot, "CQ JL1NIE PM95", Proto::Ft4, 1_000.0);
        std::thread::sleep(Duration::from_secs(8));
        let h = m.st.lock().unwrap().heard.last().cloned();
        let ok = h
            .as_ref()
            .is_some_and(|h| h.slot_ms == slot && h.text.as_deref() == Some("CQ JL1NIE PM95"));
        println!(
            "round {i}: keyed {keyed_pull}, out {out_s:.2} s: {}",
            if ok {
                "ok".into()
            } else {
                format!("{e:?} {h:?}")
            }
        );
        if !ok {
            bad.push(i);
        }
    }
    let _ = std::fs::remove_dir_all(dir);
    assert!(bad.is_empty(), "rounds {bad:?} of {rounds}");
}

/// A sound output whose program starts, takes a little audio and ends, as long as the device is away: it is not taken for back each time (that was a program started and two lines
/// written seven times a second for the length of an outage).
#[test]
fn an_output_that_dies_again_is_not_back() {
    struct Dead(Arc<AtomicU32>);
    impl AudioOut for Dead {
        fn write(&mut self, _: &[i16]) -> Result<(), String> {
            std::thread::sleep(Duration::from_millis(5));
            Err("Broken pipe".into())
        }
        fn lead_ms(&self) -> i64 {
            100
        }
        fn reopen(&mut self) -> Result<(), String> {
            self.0.fetch_add(1, Ordering::Relaxed);
            Ok(())
        }
    }
    struct Quiet;
    impl AudioIn for Quiet {
        fn read(&mut self, n: usize, _: Duration) -> Vec<i16> {
            vec![0; n]
        }
        fn flush(&mut self) -> usize {
            0
        }
        fn dropped(&self) -> u64 {
            0
        }
    }
    struct Yes;
    impl Cat for Yes {
        fn set_dial(&mut self, _: u32) -> Result<(), String> {
            Ok(())
        }
        fn dial(&mut self) -> Result<u32, String> {
            Ok(7_074_000)
        }
        fn ptt(&mut self, _: bool) -> Result<(), String> {
            Ok(())
        }
        fn keepalive(&mut self) -> Result<(), String> {
            Ok(())
        }
    }
    let tries = Arc::new(AtomicU32::new(0));
    let r = RadioAir::new(
        "test",
        Box::new(Quiet),
        Box::new(Dead(tries.clone())),
        Box::new(Yes),
    )
    .unwrap();
    std::thread::sleep(Duration::from_millis(200));
    for _ in 0..60 {
        assert!(!r.link_up(), "taken for back");
        std::thread::sleep(Duration::from_millis(50));
    }
    let n = tries.load(Ordering::Relaxed);
    assert!(n <= 5, "{n} tries in 3 s");
}
