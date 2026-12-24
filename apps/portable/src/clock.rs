// SPDX-License-Identifier: GPL-3.0-only
//! The engine's clock. Nothing in the slot path reads the wall clock directly: tests and the simulation run on [`VirtualClock`] (time moves when the engine says the audio
//! has arrived), a live run on [`PacedClock`] (UTC, optionally faster for a demonstration).

use std::collections::VecDeque;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicI64, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::cat::Cat;

/// What is added to the machine's clock to get UTC: set from the radio's GPS ([`sync_gps`], [`Discipline`]). A Zero 2 W has no RTC and, on a summit, no NTP: its clock is wherever it
/// stopped. Everything that wants UTC (the slot grid, the transmit start, the ADIF time) reads [`utc_ns`]; only the stream anchor of a network radio stays on [`raw_ns`] and is
/// corrected when it is read.
static OFFSET_NS: AtomicI64 = AtomicI64::new(0);

/// The machine's wall clock, nanoseconds since the Unix epoch. **It can jump** (a Zero 2 W has no RTC: NTP sets it whenever a phone's tethering brings the Internet, an operator
/// sets the date), so nothing but [`Discipline::follow_wall`] reads it after the start.
pub fn wall_ns() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos() as i64)
}

/// The machine's own time line: the wall clock at the first call, then the monotonic clock. It never jumps, so an offset measured against it (the GPS's) and a stream's anchor
/// stay true whatever is done to the wall clock.
pub fn raw_ns() -> i64 {
    static START: OnceLock<(Instant, i64)> = OnceLock::new();
    let (t0, wall0) = START.get_or_init(|| (Instant::now(), wall_ns()));
    wall0 + t0.elapsed().as_nanos() as i64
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
/// assumed (±0.5 s) and `false` returned for "sharp". The third value is the error bound, ns. `None` for no reads.
pub fn gps_offset(reads: &[(i64, i64)]) -> Option<(i64, bool, i64)> {
    for w in reads.windows(2) {
        if w[1].1 != w[0].1 {
            let edge = (w[0].0 + w[1].0) / 2;
            let err = (w[1].0 - w[0].0) / 2;
            return Some((w[1].1 * 1_000_000_000 - edge, true, err));
        }
    }
    let (raw, s) = *reads.last()?;
    Some((s * 1_000_000_000 + 500_000_000 - raw, false, 500_000_000))
}

/// The residual of the machine's clock from what the decodes say. Every decoded station reports its DT against our slot grid; the stations' own errors scatter around zero, ours
/// moves all of them together, so the **median DT** is our error (`time_sync.rs`'s argument, for the Pico). This takes the DTs (already without the decoder's own bias for an
/// exactly placed frame), **one per station** (a QSO partner decoded in four slots is one opinion, not four), and says how many seconds the grid is late: positive when our clock is
/// ahead of the stations'.
///
/// **When the stations do not agree there is no correction.** Measured on the 56 recorded FT8 slots of `embedded-poc/assets` (`examples/dt_scatter.rs`, 1 442 decodes, 2026-12-24):
/// a station's DT is off its slot's median by 0.11 s in the middle case, 0.93 s at the 90th percentile and 2.4 s at worst, and the median of three stations is off by more than
/// 0.35 s one time in ten, 0.98 s one in a hundred, 1.6 s at worst. When more than half of the stations, and at least three, lie within [`DtTrim::SPREAD`] of the median, it
/// is off by 0.22 s (three stations), 0.30 s (four), 0.17 s (six), 0.15 s (eight) and 0.12 s (twelve) one time in a hundred. A quiet band can still be wrong together: what bounds that is
/// [`Discipline`].
///
/// Not a GPS replacement: it removes what the GPS path leaves (its latency, a radio without GPS) from the band's own signals, slowly (a part of the median per round, never a step
/// over [`DtTrim::MAX_STEP`]), and holds still inside [`DtTrim::DEADBAND`].
#[derive(Default)]
pub struct DtTrim {
    /// The latest DT of each station, the oldest first.
    dts: VecDeque<(String, f32)>,
}

impl DtTrim {
    /// Stations it takes to move a clock that nothing else has set.
    pub const MIN: usize = 3;
    /// Stations it takes to move a clock the GPS has set (good to some 10 ms and an unknown, constant latency): three callers at a time, each up to 0.3 s off, walked it by up to 0.17 s
    /// and back all through a 30-minute run (`tests/soak.rs`, 2026-12-24).
    pub const MIN_GPS: usize = 8;
    pub const WINDOW: usize = 24;
    /// More than half of the stations must lie this close to the median.
    pub const SPREAD: f32 = 0.15;
    pub const DEADBAND: f32 = 0.03;
    pub const MAX_STEP: f32 = 0.5;
    /// The part of the median that is applied per round (the stations' own scatter is not ours to chase).
    pub const GAIN: f32 = 0.7;

    /// The DT of a decode from `station`; it takes the place of an earlier one of the same station.
    pub fn push(&mut self, station: &str, dt: f32) {
        if !dt.is_finite() {
            return;
        }
        self.dts.retain(|(s, _)| s != station);
        if self.dts.len() == Self::WINDOW {
            self.dts.pop_front();
        }
        self.dts.push_back((station.to_string(), dt));
    }

    /// Forget what was heard: the clock moved, so the DTs were against another one.
    pub fn clear(&mut self) {
        self.dts.clear();
    }

    /// The correction in seconds (to subtract from the clock's offset: `offset_ns -= c * 1e9`), if there are enough stations, they agree and the median is outside the dead band.
    /// The window is emptied when a correction is taken: the old DTs were against the old clock.
    /// `min`: how many stations are enough ([`DtTrim::MIN`], [`DtTrim::MIN_GPS`]).
    pub fn take(&mut self, min: usize) -> Option<f32> {
        let n = self.dts.len();
        if n < min {
            return None;
        }
        let mut v: Vec<f32> = self.dts.iter().map(|(_, d)| *d).collect();
        v.sort_by(f32::total_cmp);
        let med = v[n / 2];
        let near = v
            .iter()
            .filter(|d| (**d - med).abs() <= Self::SPREAD)
            .count();
        if near < Self::MIN.max(n / 2 + 1) || med.abs() < Self::DEADBAND {
            return None;
        }
        self.dts.clear();
        Some((med * Self::GAIN).clamp(-Self::MAX_STEP, Self::MAX_STEP))
    }
}

/// The station that sent a decoded message (`CQ [TOKEN] CALL [GRID]`, `TO FROM [EXCHANGE]`), `<CALL>` without its brackets; `None` for free text and an unresolved hash.
pub fn sender(text: &str) -> Option<&str> {
    let digit = |s: &str| s.bytes().any(|b| b.is_ascii_digit());
    let mut w = text.split_whitespace();
    let to = w.next()?;
    let mut call = w.next()?;
    // `CQ POTA CALL`, `CQ 007 CALL`: the directed CQ's word is not the call
    let directed = !digit(call) || (call.len() == 3 && call.bytes().all(|b| b.is_ascii_digit()));
    if to == "CQ" && directed {
        call = w.next()?;
    }
    let call = call
        .strip_prefix('<')
        .and_then(|c| c.strip_suffix('>'))
        .unwrap_or(call);
    (digit(call) && call.len() >= 3).then_some(call)
}

/// Who may move the clock, and how far: the GPS sets it, the decodes' DTs trim it **within a limit of the GPS value**.
///
/// The offset in use is [`offset_ns`]; this holds the last GPS value it is judged against. Without one (a QDX, a radio with no fix) the trim is not limited: there is nothing to
/// judge it by, and [`DtTrim`]'s agreement rule is the only guard.
///
/// **The limit, [`Discipline::LIMIT_NS`] = 0.30 s, comes from the slot flow's own deadlines**, not from the band: a clock that is ahead by `e` hears every frame `e` late, and the
/// early emit must still find the last symbol in. FT8's emit is at 14.1 s and a frame ends at 13.14 s: 0.96 s to spare; **FT4's is at 5.9 s and its frame ends at 5.54 s: 0.36 s**.
/// So a trim that is entirely wrong, on top of a GPS edge that is 0.05 s off, still leaves FT4 its emit. In the other direction the trim exists to take out the GPS path's own
/// latency, which **no radio has shown yet**: if it proves to be more than 0.30 s the trim stops at the limit and says so on stderr, and the constant part belongs in `--gps-lag-ms`.
///
/// The limit grows with the age of the GPS value by [`Discipline::DRIFT_PPM`] (a choice: twice the ±20-30 ppm of an uncompensated crystal), so a GPS that is lost does not pin the clock to a
/// value the crystal has left; synced every 10 minutes that is 0.03 s.
#[derive(Default)]
pub struct Discipline {
    gps: Option<Reference>,
    /// A GPS value far from the last one, waiting for a second that agrees.
    far: Option<i64>,
    /// The wall clock less [`raw_ns`] as last seen.
    wall: Option<i64>,
}

#[derive(Clone, Copy, Debug)]
struct Reference {
    offset_ns: i64,
    err_ns: i64,
    at_raw_ns: i64,
}

/// What [`Discipline::trim`] did with a correction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Trimmed {
    pub offset_ns: i64,
    /// The part of the correction that was refused, ns (0: all of it was taken).
    pub refused_ns: i64,
}

/// What [`Discipline::sync`] did with a GPS value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Synced {
    /// The offset now.
    Taken(i64),
    /// Too coarse to improve on what there is (no tick seen, or a slow answer around it).
    Coarse,
    /// Far from the last GPS value: it is taken if the next one agrees.
    Doubted { by_ns: i64 },
}

impl Discipline {
    pub const LIMIT_NS: i64 = 300_000_000;
    pub const DRIFT_PPM: i64 = 50;
    /// The most a GPS value's own error bound may be for it to replace an earlier one.
    pub const MAX_ERR_NS: i64 = 100_000_000;

    fn drift_ns(age_ns: i64) -> i64 {
        age_ns.max(0) / 1_000_000 * Self::DRIFT_PPM
    }

    /// How far from the GPS value the offset may be at `raw`; `None` without a GPS value.
    pub fn limit_ns(&self, raw: i64) -> Option<i64> {
        self.gps
            .map(|r| Self::LIMIT_NS + r.err_ns + Self::drift_ns(raw - r.at_raw_ns))
    }

    /// A GPS value is held.
    pub fn has_gps(&self) -> bool {
        self.gps.is_some()
    }

    /// The offset in use less the GPS value: what the DTs have trimmed.
    pub fn trimmed_ns(&self) -> Option<i64> {
        self.gps.map(|r| offset_ns() - r.offset_ns)
    }

    /// A GPS value read at `raw`. The first is taken whole. A later one moves the reference (the crystal's drift) and **keeps the trim**: the GPS path's latency, which the
    /// trim has learned, is in the new value too. One that is further from the last than the drift can explain is not believed until the next agrees with it.
    pub fn sync(&mut self, g: &GpsSync, raw: i64) -> Synced {
        let new = Reference {
            offset_ns: g.offset_ns,
            err_ns: g.err_ns,
            at_raw_ns: raw,
        };
        let Some(old) = self.gps else {
            self.gps = Some(new);
            set_offset_ns(new.offset_ns);
            return Synced::Taken(new.offset_ns);
        };
        if new.err_ns > Self::MAX_ERR_NS && new.err_ns >= old.err_ns {
            return Synced::Coarse;
        }
        let by_ns = new.offset_ns - old.offset_ns;
        let explained = Self::drift_ns(raw - old.at_raw_ns) + new.err_ns + old.err_ns + 50_000_000;
        let trim = if by_ns.abs() <= explained {
            offset_ns() - old.offset_ns
        } else if self
            .far
            .is_some_and(|f| (f - new.offset_ns).abs() <= new.err_ns + 100_000_000)
        {
            // the reference was wrong, and so was what was trimmed against it
            0
        } else {
            self.far = Some(new.offset_ns);
            return Synced::Doubted { by_ns };
        };
        self.far = None;
        self.gps = Some(new);
        let l = Self::LIMIT_NS + new.err_ns;
        let off = new.offset_ns + trim.clamp(-l, l);
        set_offset_ns(off);
        Synced::Taken(off)
    }

    /// A correction the DTs ask for (`c_ns` is subtracted from the offset), cut at the limit.
    pub fn trim(&mut self, c_ns: i64, raw: i64) -> Trimmed {
        let want = offset_ns() - c_ns;
        let off = match (self.gps, self.limit_ns(raw)) {
            (Some(r), Some(l)) => r.offset_ns + (want - r.offset_ns).clamp(-l, l),
            _ => want,
        };
        set_offset_ns(off);
        Trimmed {
            offset_ns: off,
            refused_ns: (want - off).abs(),
        }
    }

    /// Without a GPS value the wall clock is the reference, and when it is set (NTP) the offset follows it: how far it jumped, ns. With a GPS value it is ignored.
    pub fn follow_wall(&mut self, wall: i64, raw: i64) -> Option<i64> {
        let d = wall - raw;
        let jump = d - *self.wall.get_or_insert(d);
        // slower changes are the two clocks' own (NTP slews both)
        if jump.abs() < 200_000_000 {
            return None;
        }
        self.wall = Some(d);
        if self.gps.is_some() {
            return None;
        }
        set_offset_ns(offset_ns() + jump);
        Some(jump)
    }
}

/// What a GPS sync found.
#[derive(Clone, Copy, Debug)]
pub struct GpsSync {
    /// The new offset, ns.
    pub offset_ns: i64,
    /// Found at a tick of the radio's second (±a round trip), not assumed mid-second (±0.5 s).
    pub sharp: bool,
    /// The error bound: half the gap between the two reads around the tick, or 0.5 s without one.
    pub err_ns: i64,
    pub reads: usize,
}

/// Ask the radio's GPS clock until it ticks over (at most about 2.5 s), and return the offset it implies against `raw`. `Ok(None)`: the radio has no GPS clock or no fix.
/// Does not set the offset: [`Discipline::sync`] does, which can refuse one.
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
    Ok(
        gps_offset(&reads).map(|(offset_ns, sharp, err_ns)| GpsSync {
            offset_ns,
            sharp,
            err_ns,
            reads: reads.len(),
        }),
    )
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

/// [`utc_ns`]: a radio's run. **It follows the offset**, so when the GPS or the trim moves it the engine's slot boundaries, the transmitter's start and the stream's place in the
/// slot move together (a clock that had copied the offset at its start left the engine on the old grid and the other two on the new).
pub struct UtcClock;

impl Clock for UtcClock {
    fn now_ns(&self) -> i64 {
        utc_ns()
    }

    fn wait_until(&mut self, ns: i64) {
        loop {
            let left = ns - utc_ns();
            if left <= 0 {
                return;
            }
            // in pieces: the offset may be moved meanwhile
            std::thread::sleep(Duration::from_nanos(left.min(100_000_000) as u64));
        }
    }
}

/// A demonstration's time, from `origin_ns`, `speed` times as fast as the wall.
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

    /// A few callers move a clock that nothing has set, and not one that the GPS has.
    #[test]
    fn a_clock_the_gps_set_needs_more_stations() {
        let mut t = DtTrim::default();
        for i in 0..DtTrim::MIN_GPS - 1 {
            t.push(&format!("JA{i}AAA"), 0.2);
        }
        assert_eq!(t.take(DtTrim::MIN_GPS), None);
        t.push("JA9ZZZ", 0.2);
        assert!(t.take(DtTrim::MIN_GPS).is_some());
        for c in ["JA1AAA", "JA2AAA", "JA3AAA"] {
            t.push(c, 0.2);
        }
        assert!(t.take(DtTrim::MIN).is_some());
    }

    fn push(t: &mut DtTrim, dts: &[f32]) {
        for (i, d) in dts.iter().enumerate() {
            t.push(&format!("K{i}AA"), *d);
        }
    }

    #[test]
    fn the_median_dt_is_the_correction_and_scatter_is_not() {
        let mut t = DtTrim::default();
        // two stations is not enough
        push(&mut t, &[0.4, 0.42]);
        assert_eq!(t.take(DtTrim::MIN), None);
        // the grid is 0.4 s late for everyone, one station is far off: the median, a part of it
        push(&mut t, &[0.40, 0.42, -0.8, 0.38, 0.41]);
        let c = t.take(DtTrim::MIN).unwrap();
        assert!((c - 0.4 * DtTrim::GAIN).abs() < 0.03, "{c}");
        // taking empties the window: the old DTs were against the old clock
        assert_eq!(t.take(DtTrim::MIN), None);
        // scatter around zero: nothing
        push(&mut t, &[0.02, -0.01, 0.0, 0.05, -0.04]);
        assert_eq!(t.take(DtTrim::MIN), None);
        // a huge error is a step of at most MAX_STEP
        t.clear();
        push(&mut t, &[1.9, 1.8, 1.95]);
        assert_eq!(t.take(DtTrim::MIN), Some(DtTrim::MAX_STEP));
    }

    /// One badly timed station heard in slot after slot (a QSO partner) is one opinion, and stations that do not agree are none.
    #[test]
    fn one_station_or_a_disagreeing_band_moves_nothing() {
        let mut t = DtTrim::default();
        for _ in 0..DtTrim::WINDOW {
            t.push("W1AW", 0.8);
            assert_eq!(t.take(DtTrim::MIN), None, "one station, however often");
        }
        t.clear();
        // three stations of a real slot's spread: the median is one badly timed station's
        push(&mut t, &[-0.5, 0.45, 1.4]);
        assert_eq!(t.take(DtTrim::MIN), None);
        // two of four near the median is not agreement, three of four is
        t.clear();
        push(&mut t, &[0.40, 0.45, -0.6, 1.4]);
        assert_eq!(t.take(DtTrim::MIN), None);
        t.push("K2AA", 0.42);
        assert!(t.take(DtTrim::MIN).is_some());
    }

    /// A clock that is `e` s ahead is brought to 0 by repeated rounds, not past it (a gain below 1 converges).
    #[test]
    fn rounds_converge_on_the_error() {
        let mut err = 0.45f32;
        let mut t = DtTrim::default();
        for _ in 0..8 {
            push(&mut t, &[err; 3]);
            if let Some(c) = t.take(DtTrim::MIN) {
                err -= c;
            }
        }
        assert!(err.abs() < DtTrim::DEADBAND, "{err}");
    }

    #[test]
    fn the_sender_of_a_message() {
        for (m, want) in [
            ("CQ W1AW FN31", Some("W1AW")),
            ("CQ POTA W1AW FN31", Some("W1AW")),
            ("CQ 007 W1AW FN31", Some("W1AW")),
            ("CQ JL1NIE/1", Some("JL1NIE/1")),
            ("CQ DX JL1NIE/P", Some("JL1NIE/P")),
            ("JL1NIE/P W1AW -10", Some("W1AW")),
            ("JL1NIE <W1AW/7> RR73", Some("W1AW/7")),
            ("JL1NIE <...> RR73", None),
            ("TNX BOB 73 GL", None),
            ("CQ", None),
        ] {
            assert_eq!(sender(m), want, "{m}");
        }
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
        let (off, sharp, err) = gps_offset(&reads).unwrap();
        // the edge is at raw 10.43 and is the start of second 101: offset 101 - 10.43
        assert!(sharp);
        assert!((off as f64 / 1e9 - (101.0 - 10.43)).abs() < 1e-6);
        assert!(
            (err - 30_000_000).abs() < 10,
            "half the 60 ms between the reads: {err}"
        );
        let (off, sharp, _) = gps_offset(&reads[..2]).unwrap();
        assert!(!sharp);
        assert!((off as f64 / 1e9 - (100.5 - 10.40)).abs() < 1e-6);
        assert!(gps_offset(&[]).is_none());
    }
}
