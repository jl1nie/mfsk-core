// SPDX-License-Identifier: GPL-3.0-only
//! The receiver the front ends feed: FT8's slotter (`ft8.rs`) or FT4's (`ft4.rs`), one at a time, switched at run time (`proto ft8|ft4`, `config.rs`).
//!
//! Both are too large to keep side by side (FT8's producer and stores about 214 KB, FT4's slot buffer, store and two workers about 260 KB, in a 380 KB
//! heap), so a switch frees one before the other is made, and the two cores take turns: once the decode in flight is done (the slotter idle), core 1 is
//! asked to leave its loop ([`core1_main`]: it frees its own memory as it returns) and enter the other's; once it has, core 0's slotter is dropped and the
//! other made. Audio that arrives meanwhile is dropped (the slot open then is lost, as on a reconnection).

use core::sync::atomic::{AtomicU8, Ordering};

use crate::config::Proto;
use crate::{ft4, ft8, info};

/// The protocol core 1 should run, and the one it runs (0 FT8, 1 FT4).
static WANT: AtomicU8 = AtomicU8::new(0);
static IN: AtomicU8 = AtomicU8::new(u8::MAX);

fn code(p: Proto) -> u8 {
    match p {
        Proto::Ft8 => 0,
        Proto::Ft4 => 1,
    }
}

/// Whether core 1 should leave the loop of protocol `p` (polled by the loops while they wait for work).
pub fn core1_should_leave(p: Proto) -> bool {
    WANT.load(Ordering::Acquire) != code(p)
}

/// Core 1: the wanted protocol's loop, again when it returns (a switch).
pub fn core1_main() -> ! {
    WANT.store(code(crate::config::get().proto), Ordering::Release);
    loop {
        let w = WANT.load(Ordering::Acquire);
        IN.store(w, Ordering::Release);
        if w == 1 {
            ft4::core1_loop();
        } else {
            ft8::core1_loop();
        }
    }
}

pub enum Slotter {
    Ft8(ft8::Slotter),
    Ft4(ft4::Slotter),
    /// Core 1 is leaving the old loop for this protocol's.
    Switching(Proto),
}

impl Slotter {
    /// The protocol the settings name: made at once if core 1 runs it already; otherwise core 1 asked to switch first, and this side made when it has
    /// (`poll`). (A `proto` line that came before the slotter was made left core 1 in the boot's loop and nothing was decoded: 2026-12-07.)
    pub fn new() -> Self {
        let p = crate::config::get().proto;
        WANT.store(code(p), Ordering::Release);
        cortex_m::asm::sev();
        if IN.load(Ordering::Acquire) != code(p) {
            return Self::Switching(p);
        }
        match p {
            Proto::Ft8 => Self::Ft8(ft8::Slotter::new()),
            Proto::Ft4 => Self::Ft4(ft4::Slotter::new()),
        }
    }

    fn proto(&self) -> Proto {
        match self {
            Self::Ft8(_) => Proto::Ft8,
            Self::Ft4(_) => Proto::Ft4,
            Self::Switching(p) => *p,
        }
    }

    /// The slotter's work between messages (a closed slot handed on, the producer back), core 0's share of a decode, and a switch when asked for.
    pub fn poll(&mut self) {
        match self {
            Self::Ft8(s) => {
                s.poll();
                ft8::core0_help();
            }
            Self::Ft4(s) => s.poll(),
            Self::Switching(_) => {}
        }
        let want = crate::config::get().proto;
        match self {
            &mut Self::Switching(p) => {
                // core 1 has left the old loop (its memory freed) and entered the new one: core 0's side is made
                if IN.load(Ordering::Acquire) == code(p) {
                    let before = ft8::LIVE.load(Ordering::Relaxed) / 1024;
                    *self = match p {
                        Proto::Ft8 => Self::Ft8(ft8::Slotter::new()),
                        Proto::Ft4 => Self::Ft4(ft4::Slotter::new()),
                    };
                    info!("rx: now {:?} (heap {} KB, {} KB with the new slotter)", p, before, ft8::LIVE.load(Ordering::Relaxed) / 1024);
                }
            }
            _ if want != self.proto() && self.idle() => {
                info!("rx: switching to {:?}: heap {} KB", want, ft8::LIVE.load(Ordering::Relaxed) / 1024);
                // core 0's side dropped first (its open slot lost), then core 1 asked to switch
                *self = Self::Switching(want);
                WANT.store(code(want), Ordering::Release);
                cortex_m::asm::sev();
            }
            _ => {}
        }
    }

    fn idle(&self) -> bool {
        match self {
            Self::Ft8(s) => s.idle(),
            Self::Ft4(s) => s.idle(),
            Self::Switching(_) => false,
        }
    }

    pub fn push(&mut self, k0: u64, audio: &[f32], anchor: Option<i64>) {
        match self {
            Self::Ft8(s) => s.push(k0, audio, anchor),
            Self::Ft4(s) => s.push(k0, audio, anchor),
            Self::Switching(_) => {}
        }
    }

    pub fn new_stream(&mut self, fixed: bool) {
        match self {
            Self::Ft8(s) => s.new_stream(fixed),
            Self::Ft4(s) => s.new_stream(fixed),
            Self::Switching(_) => {}
        }
    }

    pub fn slots_done(&self) -> u32 {
        match self {
            Self::Ft8(s) => s.slots_done,
            Self::Ft4(s) => s.slots_done,
            Self::Switching(_) => 0,
        }
    }

    pub fn slots_dropped(&self) -> u32 {
        match self {
            Self::Ft8(s) => s.slots_dropped,
            Self::Ft4(s) => s.slots_dropped,
            Self::Switching(_) => 0,
        }
    }
}

impl core::fmt::Display for Slotter {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        match self {
            Self::Ft8(s) => write!(f, "{}", s.state()),
            Self::Ft4(s) => write!(f, "{}", s.state()),
            Self::Switching(p) => write!(f, "switching to {:?}", p),
        }
    }
}
