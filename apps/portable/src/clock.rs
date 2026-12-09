// SPDX-License-Identifier: GPL-3.0-only
//! The engine's clock. Nothing in the slot path reads the wall clock directly: tests and the simulation run on [`VirtualClock`] (time moves when the engine says the audio
//! has arrived), a live run on [`PacedClock`] (UTC, optionally faster for a demonstration).

use std::sync::atomic::{AtomicI64, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::cat::Cat;

/// What is added to the machine's clock to get UTC: set once from the radio's GPS ([`sync_gps`]). A Zero 2 W has no RTC and, on a summit, no NTP: its clock is wherever it
/// stopped. Everything that wants UTC (the slot grid, the transmit start, the ADIF time) reads [`utc_ns`]; only the stream anchor of a network radio stays on [`raw_ns`] and is
/// corrected when it is read.
static OFFSET_NS: AtomicI64 = AtomicI64::new(0);

/// The machine's own clock, nanoseconds since the Unix epoch.
pub fn raw_ns() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos() as i64)
}

pub fn offset_ns() -> i64 {
    OFFSET_NS.load(Ordering::Relaxed)
}

pub fn set_offset_ns(ns: i64) {
    OFFSET_NS.store(ns, Ordering::Relaxed);
}

/// UTC now: the machine's clock and the offset.
pub fn utc_ns() -> i64 {
    raw_ns() + offset_ns()
}

/// The offset a series of GPS reads says: `(raw ns at the middle of the request, the radio's UTC second)` in order. The radio's time has a resolution of one second, so the
/// **edge** where it ticks over is the sharp reference: the first change between two reads puts the edge between the two request times (taken at the middle of each), and the
/// offset is the second's start minus that edge's raw time (the error: half the gap between those two reads, a CI-V round trip). Without an edge, the middle of a second is
/// assumed (±0.5 s) and `false` returned for "sharp". `None` for no reads.
pub fn gps_offset(reads: &[(i64, i64)]) -> Option<(i64, bool)> {
    for w in reads.windows(2) {
        if w[1].1 != w[0].1 {
            let edge = (w[0].0 + w[1].0) / 2;
            return Some((w[1].1 * 1_000_000_000 - edge, true));
        }
    }
    let (raw, s) = *reads.last()?;
    Some((s * 1_000_000_000 + 500_000_000 - raw, false))
}

/// The residual of the machine's clock from what the decodes say. Every decoded station reports its DT against our slot grid; the stations' own errors scatter around zero, ours
/// moves all of them together, so the **median DT** is our error (`time_sync.rs`'s argument, for the Pico). This takes the DTs (already without the decoder's own bias for an
/// exactly placed frame), and once it has [`DtTrim::MIN`] of them says how many seconds the grid is late: positive when our clock is ahead of the stations'. Not a GPS
/// replacement: it removes what the GPS path leaves (its latency, a radio without GPS) from the band's own signals, slowly (a part of the median per round, never a step over
/// [`DtTrim::MAX_STEP`]), and holds still inside [`DtTrim::DEADBAND`].
#[derive(Default)]
pub struct DtTrim {
    dts: Vec<f32>,
}

impl DtTrim {
    pub const MIN: usize = 3;
    pub const WINDOW: usize = 12;
    pub const DEADBAND: f32 = 0.03;
    pub const MAX_STEP: f32 = 0.5;
    /// The part of the median that is applied per round (the stations' own scatter is not ours to chase).
    pub const GAIN: f32 = 0.7;

    pub fn push(&mut self, dt: f32) {
        if dt.is_finite() {
            if self.dts.len() == Self::WINDOW {
                self.dts.remove(0);
            }
            self.dts.push(dt);
        }
    }

    /// The correction in seconds (to subtract from the clock's offset: `offset_ns -= c * 1e9`), if the window has enough and the median is outside the dead band. The window is
    /// emptied when a correction is taken: the old DTs were against the old clock.
    pub fn take(&mut self) -> Option<f32> {
        if self.dts.len() < Self::MIN {
            return None;
        }
        let mut v = self.dts.clone();
        v.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let med = v[v.len() / 2];
        if med.abs() < Self::DEADBAND {
            // inside the band: keep a rolling window, do not hold stale DTs for ever
            self.dts.clear();
            return None;
        }
        self.dts.clear();
        Some((med * Self::GAIN).clamp(-Self::MAX_STEP, Self::MAX_STEP))
    }
}

/// What a GPS sync found.
#[derive(Clone, Copy, Debug)]
pub struct GpsSync {
    /// The new offset, ns.
    pub offset_ns: i64,
    /// Found at a tick of the radio's second (±a round trip), not assumed mid-second (±0.5 s).
    pub sharp: bool,
    pub reads: usize,
}

/// Ask the radio's GPS clock until it ticks over (at most about 2.5 s), and return the offset it implies against `raw`. `Ok(None)`: the radio has no GPS clock or no fix.
/// Does not set the offset: [`set_offset_ns`] does, so that a caller can refuse an absurd one.
pub fn sync_gps_with(cat: &mut dyn Cat, raw: &dyn Fn() -> i64) -> Result<Option<GpsSync>, String> {
    let mut reads: Vec<(i64, i64)> = Vec::new();
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_millis(2_500) {
        let a = raw();
        let got = cat.gps_utc()?;
        let b = raw();
        let Some(s) = got else {
            return Ok(None);
        };
        reads.push(((a + b) / 2, s));
        if reads.len() >= 2 && reads[reads.len() - 2].1 != s {
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    Ok(gps_offset(&reads).map(|(offset_ns, sharp)| GpsSync {
        offset_ns,
        sharp,
        reads: reads.len(),
    }))
}

/// [`sync_gps_with`] on the machine's clock.
pub fn sync_gps(cat: &mut dyn Cat) -> Result<Option<GpsSync>, String> {
    sync_gps_with(cat, &raw_ns)
}

pub trait Clock: Send {
    /// UTC nanoseconds.
    fn now_ns(&self) -> i64;
    /// Block until `ns` (a virtual clock jumps there). Never goes back.
    fn wait_until(&mut self, ns: i64);
}

/// Time that moves only when told to.
pub struct VirtualClock {
    ns: i64,
}

impl VirtualClock {
    pub fn new(start_ns: i64) -> Self {
        Self { ns: start_ns }
    }
}

impl Clock for VirtualClock {
    fn now_ns(&self) -> i64 {
        self.ns
    }

    fn wait_until(&mut self, ns: i64) {
        self.ns = self.ns.max(ns);
    }
}

/// Real time, from `origin_ns`, `speed` times as fast as the wall (1.0: UTC when `origin_ns` is now).
pub struct PacedClock {
    wall: Instant,
    origin_ns: i64,
    speed: f64,
}

impl PacedClock {
    pub fn from(origin_ns: i64, speed: f64) -> Self {
        Self {
            wall: Instant::now(),
            origin_ns,
            speed: speed.max(0.001),
        }
    }

    /// UTC now, at `speed`.
    pub fn utc(speed: f64) -> Self {
        Self::from(utc_ns(), speed)
    }
}

impl Clock for PacedClock {
    fn now_ns(&self) -> i64 {
        self.origin_ns + (self.wall.elapsed().as_nanos() as f64 * self.speed) as i64
    }

    fn wait_until(&mut self, ns: i64) {
        let dt = ns - self.now_ns();
        if dt > 0 {
            std::thread::sleep(Duration::from_nanos((dt as f64 / self.speed) as u64));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_median_dt_is_the_correction_and_scatter_is_not() {
        let mut t = DtTrim::default();
        // two stations is not enough
        t.push(0.4);
        t.push(0.42);
        assert_eq!(t.take(), None);
        // the grid is 0.4 s late for everyone, one station is far off: the median, a part of it
        for d in [0.40, 0.42, -0.8, 0.38, 0.41] {
            t.push(d);
        }
        let c = t.take().unwrap();
        assert!((c - 0.4 * DtTrim::GAIN).abs() < 0.03, "{c}");
        // taking empties the window: the old DTs were against the old clock
        assert_eq!(t.take(), None);
        // scatter around zero: nothing
        for d in [0.02, -0.01, 0.0, 0.05, -0.04] {
            t.push(d);
        }
        assert_eq!(t.take(), None);
        // a huge error is a step of at most MAX_STEP
        for d in [1.9, 1.8, 1.95] {
            t.push(d);
        }
        assert_eq!(t.take(), Some(DtTrim::MAX_STEP));
    }

    /// A clock that is `e` s ahead is brought to 0 by repeated rounds, not past it (a gain below 1 converges).
    #[test]
    fn rounds_converge_on_the_error() {
        let mut err = 0.45f32;
        let mut t = DtTrim::default();
        for _ in 0..8 {
            for _ in 0..3 {
                t.push(err);
            }
            if let Some(c) = t.take() {
                err -= c;
            }
        }
        assert!(err.abs() < DtTrim::DEADBAND, "{err}");
    }

    #[test]
    fn gps_offset_takes_the_edge_and_falls_back_to_mid_second() {
        // raw clock = true - 2 s; the radio's second ticks over between the reads at raw 10.40 s and 10.46 s
        let ns = |s: f64| (s * 1e9) as i64;
        let reads = [
            (ns(10.34), 100),
            (ns(10.40), 100),
            (ns(10.46), 101),
            (ns(10.52), 101),
        ];
        let (off, sharp) = gps_offset(&reads).unwrap();
        // the edge is at raw 10.43 and is the start of second 101: offset 101 - 10.43
        assert!(sharp);
        assert!((off as f64 / 1e9 - (101.0 - 10.43)).abs() < 1e-6);
        let (off, sharp) = gps_offset(&reads[..2]).unwrap();
        assert!(!sharp);
        assert!((off as f64 / 1e9 - (100.5 - 10.40)).abs() < 1e-6);
        assert!(gps_offset(&[]).is_none());
    }
}
