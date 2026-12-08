// SPDX-License-Identifier: GPL-3.0-only
//! What the engine listens to: a trait for "the 8 kHz audio of this slot", and two sources that need no radio.
//!
//! - [`SimAir`]: noise at a set level plus a **far station that is the other QSO machine** (an `Activator` answering our CQ's caller, or a `Hunter` calling it), driven by
//!   what we transmit. Its messages are encoded by the library's own encoder and mixed in at a chosen SNR. Seeded per slot: the same slot gives the same noise whatever
//!   slots were skipped, so a run is reproducible and no test reads a clock.
//! - [`WavAir`]: recorded 12 kHz slots (the vendored WSJT-X WAVs), taken to 8 kHz by the library's polyphase resampler. Receive only.
//!
//! The radios (IC-705 over USB or the Wi-Fi remote, a QDX) are not in this crate yet.

use std::path::Path;

use mfsk_app_shared_hosttest::activator::{Activator, Config, Heard, QsoRecord, TxMsg};
use mfsk_app_shared_hosttest::hunter::Hunter;
use mfsk_app_shared_hosttest::tx_plan;
use mfsk_core::encoder::{TxAudio, encode};
use mfsk_core::engine::dsp::resample::Polyphase12To8k;
use mfsk_core::registry::Mode;

/// The cells flow's audio rate.
pub const RATE: u32 = 8_000;
/// One FT8 slot of audio.
pub const SLOT_SAMPLES: usize = 15 * RATE as usize;
/// Where a frame starts in its slot (WSJT-X's own transmitter: boundary + 0.5 s).
const FRAME_START: usize = RATE as usize / 2;

pub trait Air: Send {
    /// The slot's 8 kHz audio, from the slot's boundary.
    fn slot(&mut self, slot_s: i64) -> Vec<i16>;
    /// We transmitted `text` in slot `slot_s` (what the air hears of us).
    fn transmitted(&mut self, _slot_s: i64, _text: &str) {}
    /// Slot `slot_s` is over: whoever is on the air decides what to send next.
    fn slot_over(&mut self, _slot_s: i64) {}
    /// A short name for the status (`source`).
    fn name(&self) -> &'static str;
}

/// A small deterministic generator (xorshift64*): the noise must not depend on a library's version or on a clock.
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed | 1)
    }

    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// In (0, 1).
    fn unit(&mut self) -> f64 {
        ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    /// Standard normal (Box-Muller).
    pub fn gauss(&mut self) -> f64 {
        let (a, b) = (self.unit(), self.unit());
        (-2.0 * a.ln()).sqrt() * (2.0 * std::f64::consts::PI * b).cos()
    }
}

/// `n` samples of white noise with standard deviation `sigma` (in `i16` counts).
pub fn noise(rng: &mut Rng, n: usize, sigma: f64) -> Vec<i16> {
    (0..n)
        .map(|_| (rng.gauss() * sigma).round().clamp(-32768.0, 32767.0) as i16)
        .collect()
}

/// The peak amplitude of a sinusoid whose power is `snr_db` against the noise in 2 500 Hz (FT8's reference bandwidth) when the noise is white with deviation `sigma` over
/// the 4 000 Hz of an 8 kHz stream.
pub fn amplitude_for_snr(snr_db: f64, sigma: f64) -> f64 {
    (2.0 * 10f64.powf(snr_db / 10.0) * sigma * sigma * 2_500.0 / 4_000.0).sqrt()
}

/// Which machine the far station runs.
#[allow(clippy::large_enum_variant)] // one value for the life of a run: boxing would only add a pointer
pub enum FarMachine {
    /// Answers a CQ it hears: starts calling the station that sent it.
    Hunt(Hunter),
    /// Calls CQ in its own slots and answers whoever calls.
    Cq(Activator),
}

/// The station at the other end.
pub struct Far {
    pub cfg: Config,
    machine: FarMachine,
    /// The parity of the slots it transmits in.
    pub parity: u8,
    pub hz: f32,
    pending: Option<(i64, String)>,
    heard: Vec<Heard>,
    decided: Option<i64>,
    /// A hunter answers the first CQ it hears, and each later one only when `repeat` (a station that keeps calling).
    pub repeat: bool,
    answered: bool,
    /// What it logged.
    pub logged: Vec<QsoRecord>,
}

impl Far {
    pub fn hunter(call: &str, grid: &str, parity: u8, hz: f32) -> Self {
        let cfg = Config::new(call, grid);
        Self {
            machine: FarMachine::Hunt(Hunter::new(cfg.clone())),
            cfg,
            parity,
            hz,
            pending: None,
            heard: Vec::new(),
            decided: None,
            repeat: false,
            answered: false,
            logged: Vec::new(),
        }
    }

    /// A station that never transmits (it has heard nobody to answer): the air is noise.
    pub fn silent() -> Self {
        let mut f = Self::hunter("W1AW", "FN31", 0, 1_000.0);
        f.answered = true;
        f
    }

    pub fn cq(call: &str, grid: &str, parity: u8, hz: f32) -> Self {
        let cfg = Config::new(call, grid);
        let mut a = Activator::new(cfg.clone());
        a.start();
        Self {
            machine: FarMachine::Cq(a),
            cfg,
            parity,
            hz,
            pending: None,
            heard: Vec::new(),
            decided: None,
            repeat: false,
            answered: false,
            logged: Vec::new(),
        }
    }

    fn call(&self) -> &str {
        self.cfg.my_call.as_str()
    }

    /// It hears `text` (a message we sent), at `snr` dB.
    fn hear(&mut self, text: &str, snr: i8) {
        let w: Vec<&str> = text.split_whitespace().collect();
        if w.len() < 2 {
            return;
        }
        if w[0] == "CQ" {
            // `CQ CALL GRID` or `CQ TOKEN CALL GRID`: a hunter answers it once
            let (from, grid) = match w.len() {
                3 => (w[1], w[2]),
                4 => (w[2], w[3]),
                _ => return,
            };
            if let FarMachine::Hunt(h) = &mut self.machine
                && h.target().is_none()
                && (self.repeat || !self.answered)
            {
                h.call(from, grid, snr);
                self.answered = true;
            }
            return;
        }
        if let Some(h) = Heard::parse(
            self.call(),
            w[0],
            w[1],
            w.get(2).copied().unwrap_or(""),
            snr,
        ) {
            self.heard.push(h);
        }
    }

    /// Slot `slot_s` is over: if the next slot is its own, decide what it sends there.
    fn slot_over(&mut self, slot_s: i64) {
        let next = slot_s + 15;
        if tx_plan::parity(next) != self.parity || self.decided == Some(next) {
            return;
        }
        self.decided = Some(next);
        let period = tx_plan::own_period(next);
        let heard = std::mem::take(&mut self.heard);
        let (tx, logged): (Option<TxMsg>, _) = match &mut self.machine {
            FarMachine::Hunt(h) => {
                let d = h.decide(period, &heard);
                (d.tx, d.logged)
            }
            FarMachine::Cq(a) => {
                let d = a.decide(period, &heard);
                (d.tx, d.logged)
            }
        };
        if let Some(l) = logged {
            self.logged.push(l);
        }
        self.pending = tx.map(|m| (next, m.text(&self.cfg).to_string()));
    }
}

/// Noise and the far station.
pub struct SimAir {
    seed: u64,
    pub sigma: f64,
    /// The far station's signal against the noise, dB in 2 500 Hz.
    pub snr_db: f64,
    pub far: Far,
}

impl SimAir {
    pub fn new(seed: u64, snr_db: f64, far: Far) -> Self {
        Self {
            seed,
            sigma: 1_000.0,
            snr_db,
            far,
        }
    }
}

impl Air for SimAir {
    fn slot(&mut self, slot_s: i64) -> Vec<i16> {
        let mut rng = Rng::new(self.seed ^ (slot_s as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let mut a = noise(&mut rng, SLOT_SAMPLES, self.sigma);
        if let Some((s, text)) = self.far.pending.take_if(|(s, _)| *s == slot_s) {
            let _ = s;
            match encode(Mode::Ft8, &text) {
                Ok(e) => {
                    let amp = amplitude_for_snr(self.snr_db, self.sigma).min(32_000.0) as i16;
                    let w = e.synthesize_i16(&TxAudio::new(RATE, self.far.hz), amp);
                    for (i, s) in w.iter().enumerate() {
                        if let Some(x) = a.get_mut(FRAME_START + i) {
                            *x = x.saturating_add(*s);
                        }
                    }
                }
                Err(err) => {
                    eprintln!("sim: the far station's message {text:?} does not encode: {err}")
                }
            }
        }
        a
    }

    fn transmitted(&mut self, _slot_s: i64, text: &str) {
        self.far
            .hear(text, self.snr_db.round().clamp(-50.0, 49.0) as i8);
    }

    fn slot_over(&mut self, slot_s: i64) {
        self.far.slot_over(slot_s);
    }

    fn name(&self) -> &'static str {
        "sim"
    }
}

/// Recorded slots, in file-name order, one per slot, round and round. Receive only.
pub struct WavAir {
    slots: Vec<Vec<i16>>,
    next: usize,
}

impl WavAir {
    /// Every `*.wav` of `dir` (12 kHz mono 16-bit: the WSJT-X sample files), at 8 kHz.
    pub fn from_dir(dir: &Path) -> std::io::Result<Self> {
        let mut files: Vec<_> = std::fs::read_dir(dir)?
            .filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "wav"))
            .collect();
        files.sort();
        let mut slots = Vec::new();
        for f in files {
            let Some(a12) = read_wav_12k(&std::fs::read(&f)?) else {
                eprintln!(
                    "wav: {} is not 12 kHz mono 16-bit PCM: skipped",
                    f.display()
                );
                continue;
            };
            slots.push(to_8k(&a12));
        }
        if slots.is_empty() {
            return Err(std::io::Error::new(
                std::io::ErrorKind::NotFound,
                "no usable *.wav in the directory",
            ));
        }
        Ok(Self { slots, next: 0 })
    }

    pub fn from_slots(slots: Vec<Vec<i16>>) -> Self {
        Self { slots, next: 0 }
    }
}

impl Air for WavAir {
    fn slot(&mut self, _slot_s: i64) -> Vec<i16> {
        let mut a = self.slots[self.next % self.slots.len()].clone();
        self.next += 1;
        a.resize(SLOT_SAMPLES, 0);
        a
    }

    fn name(&self) -> &'static str {
        "wav"
    }
}

/// The samples of a 12 kHz mono 16-bit PCM WAV, `None` for anything else.
pub fn read_wav_12k(b: &[u8]) -> Option<Vec<i16>> {
    if b.len() < 12 || &b[0..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return None;
    }
    let mut at = 12;
    let mut ok = false;
    while at + 8 <= b.len() {
        let id = &b[at..at + 4];
        let len = u32::from_le_bytes(b[at + 4..at + 8].try_into().ok()?) as usize;
        let body = b.get(at + 8..at + 8 + len.min(b.len() - at - 8))?;
        if id == b"fmt " && body.len() >= 16 {
            let fmt = u16::from_le_bytes([body[0], body[1]]);
            let ch = u16::from_le_bytes([body[2], body[3]]);
            let rate = u32::from_le_bytes(body[4..8].try_into().ok()?);
            let bits = u16::from_le_bytes([body[14], body[15]]);
            ok = fmt == 1 && ch == 1 && rate == 12_000 && bits == 16;
        } else if id == b"data" {
            if !ok {
                return None;
            }
            return Some(
                body.as_chunks::<2>()
                    .0
                    .iter()
                    .map(|c| i16::from_le_bytes(*c))
                    .collect(),
            );
        }
        at += 8 + len + (len & 1);
    }
    None
}

/// 12 kHz to 8 kHz by the library's polyphase low-pass.
pub fn to_8k(a12: &[i16]) -> Vec<i16> {
    let src: Vec<f32> = a12.iter().map(|&s| s as f32).collect();
    let mut out = Vec::with_capacity(src.len() * 2 / 3 + 8);
    Polyphase12To8k::new().push_f32(&src, &mut out);
    out.iter()
        .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
        .collect()
}
