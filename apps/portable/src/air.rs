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
use mfsk_app_shared_hosttest::tx_plan::{self, Timing};
use mfsk_core::encoder::{TxAudio, encode};
use mfsk_core::engine::dsp::resample::Polyphase12To8k;
use mfsk_core::registry::Mode;

/// The cells flow's audio rate.
pub const RATE: u32 = 8_000;
/// One FT8 slot of audio.
pub const SLOT_SAMPLES: usize = 15 * RATE as usize;

/// The protocol the engine receives and sends: FT8 (15 s slots) or FT4 (7.5 s).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Proto {
    Ft8,
    Ft4,
}

impl Proto {
    /// The DT the decoder reports for a frame placed exactly where the protocol puts it (0.5 s into the slot), seconds: not zero, so the median of the band's DTs is judged against
    /// it. Measured 2026-12-09 by `mockradio`'s `an_exactly_placed_frame_decodes_at_the_mocks_zero_dt` (FT8 -0.025, FT4 +0.048).
    pub fn dt_bias(self) -> f32 {
        match self {
            Proto::Ft8 => -0.025,
            Proto::Ft4 => 0.048,
        }
    }

    /// `ft8` / `ft4`: the words of `proto` and the status.
    pub fn name(self) -> &'static str {
        match self {
            Proto::Ft8 => "ft8",
            Proto::Ft4 => "ft4",
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        match s.to_ascii_lowercase().as_str() {
            "ft8" => Some(Proto::Ft8),
            "ft4" => Some(Proto::Ft4),
            _ => None,
        }
    }

    /// The library's mode (the encoder's, the registry's).
    pub fn mode(self) -> Mode {
        match self {
            Proto::Ft8 => Mode::Ft8,
            Proto::Ft4 => Mode::Ft4,
        }
    }

    /// The name in ADIF / `ALL.TXT`: `FT8`, `FT4`.
    pub fn label(self) -> &'static str {
        match self {
            Proto::Ft8 => "FT8",
            Proto::Ft4 => "FT4",
        }
    }

    pub fn timing(self) -> Timing {
        match self {
            Proto::Ft8 => tx_plan::FT8,
            Proto::Ft4 => tx_plan::FT4,
        }
    }

    /// The samples of one slot at the cells flow's rate.
    pub fn slot_samples(self) -> usize {
        (self.timing().period_ms as usize) * RATE as usize / 1000
    }
}
/// Where a frame starts in its slot (WSJT-X's own transmitter: boundary + 0.5 s).
const FRAME_START: usize = RATE as usize / 2;

pub trait Air: Send {
    /// The slot's 8 kHz audio, from the slot's boundary. A source that is not [`Air::live`] makes the whole slot at once; a live one is read by [`Air::chunk`] as it arrives.
    fn slot(&mut self, slot_ms: i64) -> Vec<i16>;
    /// A live source (a radio's audio): its slot is not there to be taken whole, the audio arrives with the clock. [`Air::chunk`] is read instead of [`Air::slot`], and the
    /// decoder's gain comes from the last slot of the same parity, not from this slot's peak.
    fn live(&self) -> bool {
        false
    }
    /// Live only: the next `n` samples of the slot starting at `slot_ms` (8 kHz), waiting for them; fewer, or silence, if the source stalled (the engine counts it).
    fn chunk(&mut self, _slot_ms: i64, _n: usize) -> Vec<i16> {
        Vec::new()
    }
    /// A radio: the frame for `text` in the slot at `slot_ms` is to go on the air now (the engine calls it at the slot's start): synthesised at `hz`, keyed, played. `Err` is shown
    /// and the frame is dropped. A source with no transmitter (the simulation hears us through [`Air::transmitted`]) does nothing.
    fn tx_start(
        &mut self,
        _slot_ms: i64,
        _text: &str,
        _proto: Proto,
        _hz: f32,
    ) -> Result<(), String> {
        Ok(())
    }
    /// A live source's link to its radio is up (its audio arrives).
    fn link_up(&self) -> bool {
        true
    }
    /// The slot being read was placed by the stream's own clock: its DTs say something of ours. `false` in the first slot after a (re)connection, whose start is a guess.
    fn timed(&self) -> bool {
        true
    }
    /// Begin to ask the radio's GPS for the time, in the background (about a second); `false`: there is nobody to ask, or one is being asked.
    fn gps_start(&mut self) -> bool {
        false
    }
    /// What [`Air::gps_start`] found, once: `Some(None)` when the radio had no time to give.
    fn gps_take(&mut self) -> Option<Option<crate::clock::GpsSync>> {
        None
    }
    /// The last transmit error of a source with a transmitter (PTT refused, the card stopped), once.
    fn take_error(&mut self) -> Option<String> {
        None
    }
    /// Cut the frame on the air: the key is released and the audio dropped.
    fn tx_abort(&mut self) {}
    /// Set the radio's dial frequency (Hz). A source with no radio accepts it and does nothing.
    fn set_dial(&mut self, _hz: u32) -> Result<(), String> {
        Ok(())
    }
    /// The radio's dial frequency, if it can be read.
    fn dial(&mut self) -> Option<u32> {
        None
    }
    /// We transmitted `text` in slot `slot_ms` (what the air hears of us).
    fn transmitted(&mut self, _slot_ms: i64, _text: &str) {}
    /// Slot `slot_ms` is over: whoever is on the air decides what to send next.
    fn slot_over(&mut self, _slot_ms: i64) {}
    /// Change the protocol (the slots' length, what the far station sends). A source that only has FT8's slots refuses FT4.
    fn set_proto(&mut self, p: Proto) -> Result<(), String> {
        if p == Proto::Ft8 {
            Ok(())
        } else {
            Err(format!("{}: this source has FT8 slots only", self.name()))
        }
    }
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
    pub fn unit(&mut self) -> f64 {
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
    /// The slot grid it keeps (set with the protocol).
    timing: Timing,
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
            timing: tx_plan::FT8,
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
            timing: tx_plan::FT8,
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
                // `CQ CALL` of a `/digit` call: type 4, no grid
                2 => (w[1], ""),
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

    /// Slot `slot_ms` is over: if the next slot is its own, decide what it sends there.
    fn slot_over(&mut self, slot_ms: i64) {
        let next = slot_ms + self.timing.period_ms;
        if self.timing.parity(next) != self.parity || self.decided == Some(next) {
            return;
        }
        self.decided = Some(next);
        let period = self.timing.own_period(next);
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
    proto: Proto,
}

impl SimAir {
    pub fn new(seed: u64, snr_db: f64, far: Far) -> Self {
        Self {
            seed,
            sigma: 1_000.0,
            snr_db,
            far,
            proto: Proto::Ft8,
        }
    }
}

/// The slot's noise: seeded by the slot, so the same slot has the same noise whatever slots were skipped.
fn slot_noise(seed: u64, slot_ms: i64, proto: Proto, sigma: f64) -> Vec<i16> {
    // FT8's noise is keyed by the slot's whole seconds, as it was before FT4 (so the runs measured then repeat); FT4's slots are not whole seconds, so by the millisecond
    let key = match proto {
        Proto::Ft8 => slot_ms / 1000,
        Proto::Ft4 => slot_ms,
    };
    let mut rng = Rng::new(seed ^ (key as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
    noise(&mut rng, proto.slot_samples(), sigma)
}

/// What `far` sends in this slot, if anything, into the slot's audio at `snr_db` against the noise of `sigma`, `late` samples after its place.
fn mix_in(
    a: &mut [i16],
    far: &mut Far,
    slot_ms: i64,
    proto: Proto,
    snr_db: f64,
    sigma: f64,
    late: i64,
) {
    let Some((_, text)) = far.pending.take_if(|(s, _)| *s == slot_ms) else {
        return;
    };
    match encode(proto.mode(), &text) {
        Ok(e) => {
            let amp = amplitude_for_snr(snr_db, sigma).min(32_000.0) as i16;
            let w = e.synthesize_i16(&TxAudio::new(RATE, far.hz), amp);
            for (i, s) in w.iter().enumerate() {
                if let Some(x) = usize::try_from(FRAME_START as i64 + late + i as i64)
                    .ok()
                    .and_then(|i| a.get_mut(i))
                {
                    *x = x.saturating_add(*s);
                }
            }
        }
        Err(err) => {
            eprintln!("sim: the far station's message {text:?} does not encode: {err}")
        }
    }
}

impl Air for SimAir {
    fn slot(&mut self, slot_ms: i64) -> Vec<i16> {
        let mut a = slot_noise(self.seed, slot_ms, self.proto, self.sigma);
        mix_in(
            &mut a,
            &mut self.far,
            slot_ms,
            self.proto,
            self.snr_db,
            self.sigma,
            0,
        );
        a
    }

    fn transmitted(&mut self, _slot_ms: i64, text: &str) {
        self.far
            .hear(text, self.snr_db.round().clamp(-50.0, 49.0) as i8);
    }

    fn slot_over(&mut self, slot_ms: i64) {
        self.far.slot_over(slot_ms);
    }

    fn set_proto(&mut self, p: Proto) -> Result<(), String> {
        self.proto = p;
        self.far.timing = p.timing();
        // what the far station had decided for the old grid means nothing in the new
        self.far.pending = None;
        self.far.decided = None;
        self.far.heard.clear();
        Ok(())
    }

    fn name(&self) -> &'static str {
        "sim"
    }
}

/// What became of one of a [`Crowd`]'s stations.
#[derive(Clone, Debug)]
pub struct Caller {
    pub call: String,
    /// It logged us: our RR73 (or RRR) reached it.
    pub logged: bool,
    /// It stopped answering in the middle of the exchange.
    pub left: bool,
    /// Our first RR73 was not copied: it sent its R-report again.
    pub missed_rr73: bool,
}

struct Member {
    far: Far,
    snr_db: f64,
    late: i64,
    /// Slots of ours it still answers before it is gone.
    leaves_after: Option<u32>,
    misses_rr73: bool,
    idle: u32,
    record: usize,
}

/// A pile-up: stations that answer our CQ, one to three at a time, each with its own call, frequency, level (-14 to +3 dB) and clock error (up to +-0.3 s). One in six leaves in the
/// middle of the exchange and one in eight does not copy our first RR73 and asks again; the rest work us once and are gone. Seeded: the same transmissions of ours give the same
/// crowd. What happened to each is in [`Crowd::callers`], to be held against the log.
pub struct Crowd {
    seed: u64,
    rng: Rng,
    sigma: f64,
    proto: Proto,
    here: Vec<Member>,
    callers: std::sync::Arc<std::sync::Mutex<Vec<Caller>>>,
}

impl Crowd {
    pub fn new(seed: u64) -> Self {
        Self {
            seed,
            rng: Rng::new(seed.wrapping_mul(0x9E37_79B9)),
            sigma: 1_000.0,
            proto: Proto::Ft8,
            here: vec![],
            callers: Default::default(),
        }
    }

    /// Every station so far, in the order they came: shared, so it can be read while the crowd is behind a mock radio.
    pub fn callers(&self) -> std::sync::Arc<std::sync::Mutex<Vec<Caller>>> {
        self.callers.clone()
    }

    fn arrive(&mut self, slot_ms: i64) {
        let mut callers = self.callers.lock().unwrap();
        let n = callers.len();
        let letter = |k: usize| (b'A' + (k % 26) as u8) as char;
        let call = format!(
            "J{}{}{}{}{}",
            ['A', 'E', 'F', 'G', 'H', 'I', 'K', 'M'][n % 8],
            n % 10,
            letter(n / 676),
            letter(n / 26),
            letter(n)
        );
        let mut far = Far::hunter(
            &call,
            ["PM95", "PM74", "QN02", "PM53"][n % 4],
            1 - self.proto.timing().parity(slot_ms),
            400.0 + (n * 170 % 2_000) as f32,
        );
        far.timing = self.proto.timing();
        let leaves = self.rng.unit() < 1.0 / 6.0;
        let misses_rr73 = !leaves && self.rng.unit() < 1.0 / 8.0;
        callers.push(Caller {
            call,
            logged: false,
            left: false,
            missed_rr73: false,
        });
        self.here.push(Member {
            far,
            snr_db: -14.0 + 17.0 * self.rng.unit(),
            late: ((self.rng.unit() - 0.5) * 0.6 * RATE as f64) as i64,
            leaves_after: leaves.then(|| 1 + (self.rng.unit() * 2.0) as u32),
            misses_rr73,
            idle: 0,
            record: n,
        });
    }
}

impl Air for Crowd {
    fn slot(&mut self, slot_ms: i64) -> Vec<i16> {
        let mut a = slot_noise(self.seed, slot_ms, self.proto, self.sigma);
        for m in &mut self.here {
            let sends = m.far.pending.as_ref().is_some_and(|(s, _)| *s == slot_ms);
            m.idle = if sends { 0 } else { m.idle + 1 };
            mix_in(
                &mut a, &mut m.far, slot_ms, self.proto, m.snr_db, self.sigma, m.late,
            );
        }
        // whoever has had nothing to say for four slots has gone
        self.here.retain(|m| m.idle < 4);
        a
    }

    fn transmitted(&mut self, slot_ms: i64, text: &str) {
        if text.starts_with("CQ ") && self.here.len() < 2 {
            for _ in 0..1 + (self.rng.unit() * 3.0) as usize {
                self.arrive(slot_ms);
            }
        }
        let mut callers = self.callers.lock().unwrap();
        for m in &mut self.here {
            let r = &mut callers[m.record];
            let to_it = text.split_whitespace().next() == Some(r.call.as_str());
            if to_it && let Some(k) = &mut m.leaves_after {
                if *k == 0 {
                    r.left = true;
                    m.idle = 4;
                    continue;
                }
                *k -= 1;
            }
            if to_it && m.misses_rr73 && text.ends_with(" RR73") {
                m.misses_rr73 = false;
                r.missed_rr73 = true;
                continue;
            }
            m.far.hear(text, m.snr_db.round() as i8);
        }
    }

    fn slot_over(&mut self, slot_ms: i64) {
        let mut callers = self.callers.lock().unwrap();
        for m in &mut self.here {
            m.far.slot_over(slot_ms);
            if m.idle >= 4 {
                m.far.pending = None;
            }
            callers[m.record].logged |= !m.far.logged.is_empty();
        }
    }

    fn set_proto(&mut self, p: Proto) -> Result<(), String> {
        self.proto = p;
        self.here.clear();
        Ok(())
    }

    fn name(&self) -> &'static str {
        "crowd"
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
    fn slot(&mut self, _slot_ms: i64) -> Vec<i16> {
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
