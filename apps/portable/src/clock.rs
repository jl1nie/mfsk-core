// SPDX-License-Identifier: GPL-3.0-only
//! The engine's clock. Nothing in the slot path reads the wall clock directly: tests and the simulation run on [`VirtualClock`] (time moves when the engine says the audio
//! has arrived), a live run on [`PacedClock`] (UTC, optionally faster for a demonstration).

use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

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
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos() as i64);
        Self::from(now, speed)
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
