// SPDX-License-Identifier: GPL-3.0-only
//! Finding the instant the radio's GPS clock ticks over a second — pure arithmetic over readings
//! passed in (`apps/portable/src/clock.rs`'s `gps_offset`, the same method).
//!
//! `23 00` answers whole seconds only, so one reply says which second it is and nothing about where
//! inside it: taking it as "the second just began" is wrong by a uniform 0..1 s, which is as large as
//! the FT8 slot grid's whole tolerance. Asking again and again until the seconds change places the
//! tick between two requests; the midpoint of their times is the edge, to within the round trip.
//!
//! Each reading is `(mono_us, secs)`: the middle of the request's send and the reply's arrival, on a
//! monotonic clock, and the radio's UTC seconds in the reply. What the radio does between receiving
//! the request and reading its clock is not known (a USB CI-V port: a few ms, to be measured on a
//! radio); it is inside the error this reports as `err_us`.

/// UTC (Unix seconds) from a whole reply frame to `23 00`, "MY position data" (IC-705 CI-V reference,
/// 2020-07-21, p. 25): after the command and sub-command, 27 BCD bytes: latitude 5, longitude 6,
/// altitude 4, course 2, speed 3, then the date `yyyymmddHHMMSS` 7. `None` for a frame that is not
/// that, or whose date is not a date (what a radio with no fix sends is not in the reference: to be
/// seen on one). The date's offset is derived from the field lengths, not seen on a radio.
/// Same reading as `apps/portable/src/cat.rs`. Here, not in `civ_frame`, so that the Pico (which has no `heapless` frame type) can include this file alone.
pub fn gps_utc_of(frame: &[u8]) -> Option<i64> {
    let n = frame.len();
    if n != 6 + 27 + 1 || frame[4] != 0x23 || frame[5] != 0x00 || frame[n - 1] != 0xFD {
        return None;
    }
    let d = &frame[6 + 20..n - 1];
    let bcd = |b: u8| (b >> 4 <= 9 && b & 15 <= 9).then(|| (b >> 4) as i64 * 10 + (b & 15) as i64);
    let (year, mon, day) = (bcd(d[0])? * 100 + bcd(d[1])?, bcd(d[2])?, bcd(d[3])?);
    let (h, m, sec) = (bcd(d[4])?, bcd(d[5])?, bcd(d[6])?);
    if !(2000..=2099).contains(&year)
        || !(1..=12).contains(&mon)
        || !(1..=31).contains(&day)
        || h > 23
        || m > 59
        || sec > 60
    {
        return None;
    }
    // days from the civil date (H. Hinnant's algorithm)
    let y = year - (mon <= 2) as i64;
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * (mon + if mon > 2 { -3 } else { 9 }) + 2) / 5 + day - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + doe - 719_468;
    Some(days * 86_400 + h * 3600 + m * 60 + sec)
}

/// A reading placed on the radio's second.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fix {
    /// The monotonic time, µs, at which the radio's clock read `utc_secs` exactly (`sharp`), or the
    /// reading's own time (not sharp: the radio's clock is somewhere in `utc_secs .. utc_secs + 1`).
    pub mono_us: i64,
    pub utc_secs: i64,
    /// Found at a tick, to within `err_us`; not assumed to be mid-second.
    pub sharp: bool,
    /// The two readings' gap, µs: the most the edge can be off by (a half of it each way).
    pub err_us: i64,
}

impl Fix {
    /// UTC µs at the monotonic time `now_mono_us` (a second not sharp is taken at its midpoint, ±0.5 s).
    pub fn utc_us_at(&self, now_mono_us: i64) -> i64 {
        let base = self.utc_secs * 1_000_000 + if self.sharp { 0 } else { 500_000 };
        base + (now_mono_us - self.mono_us)
    }
}

/// Collects readings until the radio's seconds change.
#[derive(Clone, Copy, Debug, Default)]
pub struct EdgeFinder {
    prev: Option<(i64, i64)>,
    last: Option<(i64, i64)>,
}

impl EdgeFinder {
    pub const fn new() -> Self {
        Self {
            prev: None,
            last: None,
        }
    }

    /// Forget the readings (a new sync).
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// One reading. `Some` when `secs` differs from the one before: the tick lies between the two.
    /// A reading that goes back in time or whose seconds go backwards is dropped (a reordered reply).
    pub fn feed(&mut self, mono_us: i64, secs: i64) -> Option<Fix> {
        if let Some((t, s)) = self.last {
            if mono_us <= t || secs < s {
                return None;
            }
            if secs != s {
                self.prev = Some((t, s));
                self.last = Some((mono_us, secs));
                return Some(Fix {
                    mono_us: (t + mono_us) / 2,
                    utc_secs: secs,
                    sharp: true,
                    err_us: mono_us - t,
                });
            }
        }
        self.last = Some((mono_us, secs));
        None
    }

    /// The best that can be said with no tick seen: the latest reading, taken to be mid-second.
    pub fn mid_second(&self) -> Option<Fix> {
        self.last.map(|(t, s)| Fix {
            mono_us: t,
            utc_secs: s,
            sharp: false,
            err_us: 1_000_000,
        })
    }
}

/// Whether a step of the machine's clock from `before_us` to `after_us` (both UTC µs) is worth
/// taking: not below `min_us` (a clock already right is not touched), and not above `max_us` when
/// the clock was already good (`had_good_clock`): a radio whose GPS has drifted to a date months
/// away would otherwise drag a good clock there.
pub fn step_worth_taking(before_us: Option<i64>, after_us: i64, had_good_clock: bool) -> bool {
    const MIN_US: i64 = 20_000;
    const MAX_US: i64 = 3_600_000_000;
    match before_us {
        None => true,
        Some(b) => {
            let d = (after_us - b).abs();
            d >= MIN_US && (!had_good_clock || d <= MAX_US)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A radio whose second `n` begins at mono `edge + n * 1e6`; read every `gap` µs, `rtt` apart.
    fn read(edge: i64, t: i64) -> i64 {
        1_000 + (t - edge).div_euclid(1_000_000)
    }

    #[test]
    fn the_edge_is_the_midpoint_of_the_two_readings_around_it() {
        let edge = 7_300_000; // the tick, on the board's clock
        let mut f = EdgeFinder::new();
        let mut fix = None;
        let mut t = 6_500_000;
        while fix.is_none() {
            fix = f.feed(t, read(edge, t));
            t += 20_000;
        }
        let fix = fix.unwrap();
        assert!(fix.sharp);
        assert_eq!(fix.utc_secs, 1_000);
        assert!((fix.mono_us - edge).abs() <= fix.err_us / 2, "{fix:?}");
        assert_eq!(fix.err_us, 20_000);
        // UTC a second after the edge
        assert_eq!(fix.utc_us_at(fix.mono_us + 1_000_000), 1_001_000_000);
    }

    #[test]
    fn no_tick_seen_is_taken_at_mid_second_and_says_so() {
        let mut f = EdgeFinder::new();
        assert_eq!(f.feed(1_000_000, 5), None);
        assert_eq!(f.feed(1_020_000, 5), None);
        let m = f.mid_second().unwrap();
        assert!(!m.sharp);
        assert_eq!(m.utc_us_at(1_020_000), 5_500_000);
        assert!(EdgeFinder::new().mid_second().is_none());
    }

    #[test]
    fn a_reply_out_of_order_is_dropped() {
        let mut f = EdgeFinder::new();
        f.feed(1_000_000, 5);
        assert_eq!(f.feed(900_000, 6), None); // earlier than the last
        assert_eq!(f.feed(1_100_000, 4), None); // seconds going back
        assert!(f.feed(1_200_000, 6).is_some());
    }

    #[test]
    fn a_clock_already_right_or_absurdly_far_is_not_stepped() {
        assert!(step_worth_taking(None, 5, false)); // no clock: take it
        assert!(!step_worth_taking(Some(1_000_000_000), 1_000_010_000, true)); // 10 ms
        assert!(step_worth_taking(Some(1_000_000_000), 1_000_500_000, true));
        assert!(!step_worth_taking(Some(0), 7_200_000_000, true)); // two hours from a good clock
        assert!(step_worth_taking(Some(0), 7_200_000_000, false)); // from an RTC-seeded one
    }
}
