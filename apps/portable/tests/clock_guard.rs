// SPDX-License-Identifier: GPL-3.0-only
//! The clock's guard (`clock::Discipline`): the GPS sets the clock, the decodes' DTs trim it within a limit of the GPS value. Its own test binary and one test after another in it: the
//! clock's offset is one value for the process. Virtual time but for the clock's own time line; nothing here waits.

mod common;
use common::{load, reference};
use std::sync::Mutex;

use mfsk_portable::air::{Air, SLOT_SAMPLES, to_8k};
use mfsk_portable::clock::{
    Discipline, GpsSync, Synced, UtcClock, VirtualClock, offset_ns, raw_ns, set_offset_ns, utc_ns,
};
use mfsk_portable::engine::Engine;

static ONE: Mutex<()> = Mutex::new(());
const MS: i64 = 1_000_000;

fn gps(offset_ms: i64) -> GpsSync {
    GpsSync {
        offset_ns: offset_ms * MS,
        sharp: true,
        err_ns: 10 * MS,
        reads: 30,
    }
}

/// A radio that hears the same recorded slot every 15 s, placed by true UTC: read by a clock that is `offset_ns()` off it, the slot shifts by as much, as it does on a radio.
struct Band {
    a: Vec<i16>,
    /// The true offset (what a right clock would have), ns.
    truth: i64,
    at: usize,
}
impl Air for Band {
    fn slot(&mut self, _: i64) -> Vec<i16> {
        Vec::new()
    }
    fn live(&self) -> bool {
        true
    }
    fn chunk(&mut self, slot_ms: i64, n: usize) -> Vec<i16> {
        let _ = slot_ms;
        // our boundary falls `offset - truth` early
        let shift = (offset_ns() - self.truth) / 125_000;
        let v = (0..n)
            .map(|i| {
                let k = (self.at + i) as i64 - shift;
                self.a
                    .get(k.rem_euclid(SLOT_SAMPLES as i64) as usize)
                    .copied()
                    .unwrap_or(0)
            })
            .collect();
        self.at = (self.at + n) % SLOT_SAMPLES;
        v
    }
    fn name(&self) -> &'static str {
        "band"
    }
}

/// Twelve slots of a recorded band whose stations sit 0.95 s late (a WSJT-X sample file, not a synchronized band): the engine's offset after them.
fn offset_after(guarded: bool) -> f64 {
    let a12 = load("191111_110615.wav");
    let mut e = Engine::new(
        Box::new(VirtualClock::new(0)),
        Box::new(Band {
            a: to_8k(&a12),
            truth: 0,
            at: 0,
        }),
    );
    e.dt_trim = true;
    set_offset_ns(0);
    if guarded {
        e.gps_synced(&gps(0));
    }
    for i in 0..12 {
        e.step_slot(1_796_731_200_000 + 15_000 * i);
    }
    assert!(e.decodes.len() > 12 * 10, "{}", e.decodes.len());
    let off = offset_ns() as f64 / 1e9;
    set_offset_ns(0);
    off
}

/// **The band is wrong and the GPS is right.** Without the guard the clock follows the band away by its whole error, 0.95 s, and our frames with it; with it, no further than the limit.
#[test]
fn a_badly_timed_band_moves_a_gps_clock_no_further_than_the_limit() {
    let _g = ONE.lock().unwrap_or_else(|e| e.into_inner());
    let mut dt: Vec<f32> = reference(&load("191111_110615.wav"))
        .iter()
        .map(|r| r.1)
        .collect();
    dt.sort_by(f32::total_cmp);
    let band = dt[dt.len() / 2];
    assert!(band > 0.9, "the recording's stations are late: {band}");

    let free = offset_after(false);
    println!(
        "the band's median DT {band:+.2} s; without a GPS value the clock went to {free:+.3} s"
    );
    assert!(
        (free + 0.95).abs() < 0.1,
        "without the guard this test must show the harm: {free}"
    );
    let held = offset_after(true);
    println!("with one it stays at {held:+.3} s");
    let limit = (Discipline::LIMIT_NS + 10 * MS) as f64 / 1e9;
    assert!(held.abs() <= limit + 0.001, "{held}");
    assert!(held < -0.25, "and the trim still works up to there: {held}");
}

/// The trim that the DTs earned stays when the GPS is read again (its latency is in the new value too), the drift between is followed, and one value that is far off is not believed
/// alone.
#[test]
fn a_second_gps_value_moves_the_reference_and_keeps_the_trim() {
    let _g = ONE.lock().unwrap_or_else(|e| e.into_inner());
    let raw = 1_000_000_000_000_000i64;
    let mut d = Discipline::default();
    set_offset_ns(0);
    // the machine is a day off: the first value is taken whole
    assert_eq!(
        d.sync(&gps(86_400_000), raw),
        Synced::Taken(86_400_000 * MS)
    );
    // the DTs say the radio's time is 0.2 s late: inside the limit, taken
    let t = d.trim(-200 * MS, raw);
    assert_eq!((t.offset_ns, t.refused_ns), (86_400_200 * MS, 0));
    // ten minutes on, the crystal has drifted 20 ms: the trim stays on top
    let raw = raw + 600_000 * MS;
    assert_eq!(
        d.sync(&gps(86_400_020), raw),
        Synced::Taken(86_400_220 * MS)
    );
    assert_eq!(d.trimmed_ns(), Some(200 * MS));
    // more in the same direction is cut at the limit, and the part refused is told
    let t = d.trim(-500 * MS, raw);
    assert_eq!(d.trimmed_ns(), Some(310 * MS));
    assert_eq!(t.refused_ns, 390 * MS);
    // a value 5 s off: once is a doubt and changes nothing, twice is the radio's time
    let before = offset_ns();
    assert!(matches!(
        d.sync(&gps(86_405_000), raw),
        Synced::Doubted { .. }
    ));
    assert_eq!(offset_ns(), before);
    assert_eq!(
        d.sync(&gps(86_405_010), raw + 60_000 * MS),
        Synced::Taken(86_405_010 * MS)
    );
    // a slow answer does not replace a sharp one
    let coarse = GpsSync {
        err_ns: 900 * MS,
        ..gps(86_405_400)
    };
    assert_eq!(d.sync(&coarse, raw + 60_000 * MS), Synced::Coarse);
    set_offset_ns(0);
}

/// The limit widens with the age of the GPS value, by what the crystal may have drifted: a lost GPS does not pin the clock.
#[test]
fn the_limit_grows_with_the_age_of_the_gps_value() {
    let mut d = Discipline::default();
    assert_eq!(d.limit_ns(0), None, "no GPS value, no limit");
    let _g = ONE.lock().unwrap_or_else(|e| e.into_inner());
    d.sync(&gps(0), 0);
    set_offset_ns(0);
    assert_eq!(d.limit_ns(0), Some(310 * MS));
    assert_eq!(d.limit_ns(600_000 * MS), Some(340 * MS));
    assert_eq!(d.limit_ns(4 * 3_600_000 * MS), Some(1_030 * MS));
}

/// The wall clock is set while the app runs (a phone's tethering brings NTP to a machine with no RTC). With a GPS value nothing moves; without one the new time is taken.
#[test]
fn a_wall_clock_that_is_set_does_not_move_a_gps_clock() {
    let _g = ONE.lock().unwrap_or_else(|e| e.into_inner());
    let raw = raw_ns();
    set_offset_ns(0);
    let mut d = Discipline::default();
    assert_eq!(d.follow_wall(raw, raw), None);
    assert_eq!(d.follow_wall(raw + 50 * MS, raw), None, "a slew");
    assert_eq!(d.follow_wall(raw + 9_000 * MS, raw), Some(9_000 * MS));
    assert_eq!(offset_ns(), 9_000 * MS);
    assert_eq!(d.follow_wall(raw + 9_000 * MS, raw), None, "once");
    d.sync(&gps(1_234), raw);
    assert_eq!(d.follow_wall(raw - 86_400_000 * MS, raw), None);
    assert_eq!(offset_ns(), 1_234 * MS);
    set_offset_ns(0);
}

/// The engine's clock follows the offset, and its slots follow the clock: moved past slots it goes to the one it is in, not through them one by one; moved back, it does not wait.
#[test]
fn the_slots_follow_a_clock_that_is_set() {
    let _g = ONE.lock().unwrap_or_else(|e| e.into_inner());
    set_offset_ns(0);
    let e = Engine::new(
        Box::new(UtcClock),
        Box::new(Band {
            a: vec![],
            truth: 0,
            at: 0,
        }),
    );
    let now = || utc_ns().div_euclid(MS);
    // (5 s into a slot, whatever the time is now)
    let into = |ms: i64| set_offset_ns(offset_ns() + (ms - now().rem_euclid(15_000)) * MS);
    into(5_000);
    let cur = now() - now().rem_euclid(15_000);
    assert_eq!(
        e.next_slot(cur - 15_000),
        cur,
        "a little late: the slot it is in"
    );
    assert_eq!(e.next_slot(cur), cur + 15_000);
    // three days on: the next boundary there, not 17 280 slots
    set_offset_ns(offset_ns() + 3 * 86_400_000 * MS);
    assert_eq!(e.next_slot(cur), cur + 3 * 86_400_000 + 15_000);
    // and back
    let later = cur + 3 * 86_400_000;
    set_offset_ns(offset_ns() - 3 * 86_400_000 * MS);
    assert_eq!(e.next_slot(later), cur + 15_000);
    set_offset_ns(0);
}
