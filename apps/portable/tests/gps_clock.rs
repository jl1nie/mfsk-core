// SPDX-License-Identifier: GPL-3.0-only
//! The machine's clock from the IC-705's GPS, over the network remote against the mock radio. Real time (the sync waits for the radio's second to tick), but it asserts the
//! result, not the speed. The machine's clock is simulated wrong by a closure: the process's own clock is not touched.

use mfsk_portable::air::{Far, Proto, SimAir};
use mfsk_portable::cat::Cat;
use mfsk_portable::clock::{raw_ns, sync_gps_with};
use mfsk_portable::icomnet::{Config, connect};
use mfsk_portable::mockradio::{MockRadio, World};
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

/// A mock radio with a world behind it: it streams audio, which is what the client waits for before it calls the link up.
fn radio() -> MockRadio {
    let world = World {
        air: Box::new(SimAir::new(
            1,
            -10.0,
            Far::hunter("W1AW", "FN31", 0, 1_000.0),
        )),
        proto: Proto::Ft4,
    };
    MockRadio::start_with_world("user", "secret", world)
}

fn cat_of(mock: &MockRadio) -> mfsk_portable::icomnet::IcomCat {
    let cfg = Config::new(&mock.addr.to_string(), "user", "secret").unwrap();
    let parts = connect(cfg).unwrap();
    let t = Instant::now();
    while !parts.health.up.load(Ordering::Relaxed) {
        assert!(
            t.elapsed() < Duration::from_secs(20),
            "the mock radio did not stream"
        );
        std::thread::sleep(Duration::from_millis(50));
    }
    parts.cat
}

/// A machine whose clock is `skew_s` seconds wrong finds the offset that puts it right, to the round trip.
#[test]
fn a_clock_that_is_seven_seconds_slow_is_set_right_from_the_gps_clock() {
    let mock = radio();
    let mut cat = cat_of(&mock);
    for skew_ms in [-7_300i64, 2_000_000_000, 400] {
        let raw = move || raw_ns() + skew_ms * 1_000_000;
        let g = sync_gps_with(&mut cat, &raw)
            .unwrap()
            .expect("the mock has a fix");
        // the offset puts the skewed clock back on the true one: skewed + offset = true (= raw_ns)
        let err_ms = (g.offset_ns + skew_ms * 1_000_000) as f64 / 1e6;
        println!(
            "skew {skew_ms} ms: offset {:.1} ms, sharp {}, {} reads, error {err_ms:.1} ms",
            g.offset_ns as f64 / 1e6,
            g.sharp,
            g.reads
        );
        assert!(
            g.sharp,
            "no tick of the radio's second seen in {} reads",
            g.reads
        );
        assert!(err_ms.abs() < 100.0, "{err_ms} ms");
    }
}

/// A radio with no fix gives no offset, and the machine's clock stays.
#[test]
fn a_radio_without_a_fix_gives_no_offset() {
    let mock = radio();
    mock.st.lock().unwrap().gps_no_fix = true;
    let mut cat = cat_of(&mock);
    assert_eq!(cat.gps_utc().unwrap(), None);
    assert!(sync_gps_with(&mut cat, &raw_ns).unwrap().is_none());
}

/// The GPS receiver's own latency is not known to this side: a clock 300 ms behind true UTC shows as exactly that much error, which the DT stage is to take out.
#[test]
fn a_gps_clock_that_lags_shows_as_its_lag() {
    let mock = radio();
    mock.st.lock().unwrap().gps_lag_ms = 300;
    let mut cat = cat_of(&mock);
    let g = sync_gps_with(&mut cat, &raw_ns).unwrap().unwrap();
    let err_ms = g.offset_ns as f64 / 1e6;
    println!("lag 300 ms: offset {err_ms:.1} ms");
    assert!((err_ms + 300.0).abs() < 100.0, "{err_ms}");
}
