// SPDX-License-Identifier: GPL-3.0-only
//! The QSO machines of one station as one value: who owns the transmitter ([`Role`]: the CQ side [`crate::activator`], the caller's side [`crate::hunter`], or
//! nothing), the stations heard, what is armed, the decisions made at the end of each slot, and the lines that drive it (`me`, `cq`, `call`, ...).
//!
//! **Moved out of `rp2350-wifi/src/qso.rs`** (`qso.rs` at `c4764082`: `State`, `decoded`, `slot_done`, `command`), which kept it in a critical-section static with its
//! logging and its frame hand-off; this is the same logic with those taken off, so a second program (`apps/portable`, the Zero 2 W's) runs the machines the Pico runs
//! rather than a copy of them. **Pure**: no clock, no I/O, no allocation (`heapless`); every time is an argument, so `hosttest/mfsk-app-shared` runs each case.
//! What the firmware keeps: the lock around a `Session`, `info!` lines, the frame for the transmitter, the decoder's QSO context, and the packing of a message into tones.
//!
//! **One transmitter owner, by construction**: `role` is one enum, so a `cq` while calling replaces the caller's machine (`qso.rs` did the same) and no decision ever
//! carries two machines' messages.
//!
//! **Divergence from `qso.rs`, deliberate**: the count of contacts is the session's ([`Activation`]), not the CQ machine's. There `cq` made a new `Activator`, whose count
//! starts at 0, so CQ -> call -> CQ lost the contacts so far and a target was counted from the last `cq`. Here a contact logged by either machine adds to the activation,
//! and a new `Activator` is given what is left of the target. The activator's memory of recent partners (its `Recent`, for a repeat of R-report) does not survive a
//! switch, as before. Whether a contact made by calling counts under the SOTA / POTA rules is **not decided** (`docs/notes/ZERO2W_WEB_UI.md`, question 9c): each
//! [`Logged`] says which machine made it, so the rule is one line once it is read.
//!
//! Heard messages are pooled (`to_pool`) only when addressed to this station; every decode, addressed or not, updates the station list (what `call` picks from).

use heapless::{String, Vec};

use crate::activator::{
    Activator, Call, Config, CqModifier, Heard, PartnerStage, Phase, QsoRecord, TxMsg,
};
use crate::hunter::{HuntPhase, Hunter};
use crate::tx_plan::{self, Timing};
use crate::web_ui::{ApRung, QsoPhase, QsoRole, QsoStatus};

/// Our audio frequency unless `txdf` says otherwise.
pub const TX_DF: f32 = 1_500.0;
/// Transmissions an `arm` allows before the session disarms itself.
pub const ARMED_PERIODS: u16 = 10;
/// Stations remembered from the decodes (for `call`): the latest of each.
pub const STATIONS: usize = 32;
/// Messages addressed to this station kept for the next decision.
pub const HEARD_MAX: usize = 16;

#[derive(Clone)]
struct Station {
    call: Call,
    grid: String<6>,
    snr: i8,
    freq: f32,
    dt: f32,
    slot_ms: i64,
}

#[allow(clippy::large_enum_variant)]
enum Role {
    Off,
    Cq(Activator),
    Hunt(Hunter),
}

/// The contacts of one outing, whichever machine made them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Activation {
    pub logged: u16,
    /// Stop the CQ side after this many in all; 0 = never.
    pub target: u16,
}

/// A SOTA or POTA reference (`JA/TK-001`, `JA-0001`).
#[derive(Clone, Debug, PartialEq, Eq)]
struct Reference {
    pota: bool,
    id: String<16>,
}

/// What a decision logged: the record, the settings it was made under, and which machine made it.
///
/// **`sent`**: the closing message of this contact (the RR73 or the 73) was armed, so it is going out. A machine that is not armed (never armed, the armed
/// transmissions used up, or after `disarm`) still runs and still logs what it decides: `sent` is false for those, and the partner never received the closing message.
/// `qso.rs` logged them all alike; whether an unsent contact belongs in a log is for the log writer to decide, not hidden here.
#[derive(Clone, Debug)]
pub struct Logged {
    pub rec: QsoRecord,
    pub cfg: Config,
    pub by: QsoRole,
    pub sent: bool,
}

/// What one decision produced, for the lines and the frame.
#[derive(Clone, Debug)]
pub struct Outcome {
    /// The slot (UTC seconds of its boundary) the message is for.
    pub tx_slot: i64,
    pub tx: Option<(TxMsg, Config)>,
    pub logged: Option<Logged>,
    /// `Some(n)`: a transmission was armed and `n` are left after it; `None`: dry.
    pub armed_left: Option<u16>,
    pub phase: QsoPhase,
    /// The machine ended with this decision (the CQ side stopped, the caller gave up): the session is `Off` again.
    pub stopped: bool,
    /// The decoder's QSO context: (my call, their call, what they are expected to send, their frequency, their DT).
    pub ctx: Option<(Call, Call, PartnerStage, f32, f32)>,
}

/// What [`Session::slot_done`] found. Returned by value and matched at once; boxing the decision would need `alloc`, which this module does without.
#[derive(Clone, Debug)]
#[allow(clippy::large_enum_variant)]
pub enum Slot {
    /// Not a slot to decide for: no machine, the next slot is the partner's, or already decided.
    None,
    /// The frame's start has passed ([`tx_plan::cut_samples`] says no): nothing is sent for this slot, the heard messages wait for the next.
    TooLate(i64),
    Decided(Outcome),
}

/// What a command asks of the firmware beyond the change it made to the session.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Effect {
    None,
    /// `disarm`: no frame waits and the one on the air is dropped.
    Abort,
    /// `stop`: as `Abort`, and the decoder's QSO context goes too.
    Stop,
}

/// Whether `call` / `grid` pack into a message (the firmware passes `mfsk_core::msg::wsjt77::pack77`'s verdict: this crate has no codec).
pub type Packs = fn(call: &str, grid: &str) -> bool;

pub struct Session {
    me: Option<(Call, String<6>)>,
    role: Role,
    tx_parity: u8,
    txdf: f32,
    /// Transmissions left; 0: dry.
    armed: u16,
    /// Whether the decoder's a-priori rung is aimed at the partner; the firmware reports it ([`Session::set_ap`]).
    ap: ApRung,
    /// Messages addressed to this station since the last decision.
    heard: Vec<Heard, HEARD_MAX>,
    /// The transmit slot last decided for.
    decided: Option<i64>,
    stations: Vec<Station, STATIONS>,
    activation: Activation,
    /// The slot grid (FT8's by default): slots are named by their start in UTC milliseconds.
    timing: Timing,
    /// The award reference of this activation (`ref SOTA JA/TK-001`): written to each ADIF record.
    reference: Option<Reference>,
    phase: QsoPhase,
    /// The text decided for the next own slot (what the page shows); empty when nothing.
    next_tx: String<40>,
}

impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}

fn strip_hash(c: &str) -> &str {
    c.strip_prefix('<')
        .and_then(|x| x.strip_suffix('>'))
        .unwrap_or(c)
}

fn is_grid4(s: &str) -> bool {
    let b = s.as_bytes();
    b.len() == 4
        && (b'A'..=b'R').contains(&b[0])
        && (b'A'..=b'R').contains(&b[1])
        && b[2].is_ascii_digit()
        && b[3].is_ascii_digit()
        && s != "RR73"
}

/// `x` rounded to the nearest integer, halves away from zero (`libm::roundf`, which `qso.rs` used; `core` has no `round`).
fn round_away(x: f32) -> f32 {
    if x >= 0.0 {
        (x + 0.5) as i32 as f32
    } else {
        (x - 0.5) as i32 as f32
    }
}

impl Session {
    pub const fn new() -> Self {
        Self {
            me: None,
            role: Role::Off,
            tx_parity: 0,
            txdf: TX_DF,
            armed: 0,
            ap: ApRung::Idle,
            heard: Vec::new(),
            decided: None,
            stations: Vec::new(),
            activation: Activation {
                logged: 0,
                target: 0,
            },
            timing: tx_plan::FT8,
            reference: None,
            phase: QsoPhase::Idle,
            next_tx: String::new(),
        }
    }

    fn cfg(&self) -> Option<Config> {
        self.me.as_ref().map(|(c, g)| Config::new(c, g))
    }

    fn station(&self, call: &str) -> Option<&Station> {
        self.stations.iter().find(|s| s.call.as_str() == call)
    }

    /// The partner being worked and what they are expected to send next (the decoder's AP aims at it).
    pub fn partner_expectation(&self) -> Option<(&str, PartnerStage)> {
        match &self.role {
            Role::Off => None,
            Role::Cq(a) => a.partner_expectation(),
            Role::Hunt(h) => h.partner_expectation(),
        }
    }

    pub fn tx_parity(&self) -> u8 {
        self.tx_parity
    }

    pub fn txdf(&self) -> f32 {
        self.txdf
    }

    pub fn armed(&self) -> u16 {
        self.armed
    }

    /// `("SOTA" | "POTA", the reference)` set by `ref`, if any.
    pub fn reference(&self) -> Option<(&'static str, &str)> {
        self.reference
            .as_ref()
            .map(|r| (if r.pota { "POTA" } else { "SOTA" }, r.id.as_str()))
    }

    /// The slot grid in use.
    pub fn timing(&self) -> Timing {
        self.timing
    }

    /// Change the slot grid (FT8 <-> FT4). The caller does it with the machines off: a half-way QSO of one mode means nothing in the other, and the slots of the old grid are not
    /// the new one's.
    pub fn set_timing(&mut self, t: Timing) {
        self.timing = t;
        self.decided = None;
        self.heard.clear();
    }

    pub fn activation(&self) -> Activation {
        self.activation
    }

    pub fn stations_heard(&self) -> usize {
        self.stations.len()
    }

    pub fn me(&self) -> Option<(&str, &str)> {
        self.me.as_ref().map(|(c, g)| (c.as_str(), g.as_str()))
    }

    /// The QSO part of the web status: borrowed from the session, so the caller builds `Status` under the same lock.
    pub fn snapshot(&self) -> QsoStatus<'_> {
        QsoStatus {
            role: match &self.role {
                Role::Off => QsoRole::Off,
                Role::Cq(_) => QsoRole::Cq,
                Role::Hunt(_) => QsoRole::Call,
            },
            phase: self.phase,
            partner: match &self.role {
                Role::Hunt(h) => h.target().unwrap_or(""),
                _ => self.partner_expectation().map_or("", |(c, _)| c),
            },
            next_tx: self.next_tx.as_str(),
            logged: self.activation.logged,
            target: self.activation.target,
            armed_left: self.armed,
            ap: self.ap,
        }
    }

    /// The firmware says whether the decoder's QSO context (`ApContext::new`) exists for the partner of the slot just decided: `partner` is whether there is one
    /// (`Outcome::ctx` is `Some`), `built` whether the context was made. Returns `true` exactly when the rung has just gone off for a partner (log it once per QSO:
    /// a slot without a partner resets it).
    pub fn set_ap(&mut self, partner: bool, built: bool) -> bool {
        let new = match (partner, built) {
            (false, _) => ApRung::Idle,
            (true, true) => ApRung::On,
            (true, false) => ApRung::Off,
        };
        let went_off = new == ApRung::Off && self.ap != ApRung::Off;
        self.ap = new;
        went_off
    }

    /// A decode of slot `slot_ms` (its text, SNR, frequency, DT): the station remembered, and with `to_pool` a message addressed to this station kept for the next
    /// decision. Ported as it was in `qso.rs`.
    pub fn decoded(
        &mut self,
        slot_ms: i64,
        text: &str,
        snr: f32,
        freq: f32,
        dt: f32,
        to_pool: bool,
    ) {
        let mut w: Vec<&str, 6> = Vec::new();
        for t in text.split_whitespace() {
            if w.push(t).is_err() {
                break;
            }
        }
        if w.len() < 2 {
            return;
        }
        let snr = round_away(snr).clamp(-50.0, 49.0) as i8;
        // the sender and its grid: `CQ [TOKEN] CALL [GRID]`, or `TO FROM [EXCHANGE]`
        let (from, grid) = if w[0] == "CQ" {
            let rest = &w[1..];
            match rest {
                [c] => (*c, ""),
                [c, g] if is_grid4(g) => (*c, *g),
                [_, c] => (*c, ""),
                [_, c, g, ..] => (*c, if is_grid4(g) { *g } else { "" }),
                _ => return,
            }
        } else {
            (
                w[1],
                w.get(2).copied().filter(|g| is_grid4(g)).unwrap_or(""),
            )
        };
        let from = strip_hash(from);
        if from == "..." || from.is_empty() {
            return;
        }
        let Ok(call) = Call::try_from(from) else {
            return;
        };
        let keep_grid = self
            .station(from)
            .map(|s| s.grid.clone())
            .unwrap_or_default();
        let s = Station {
            call,
            grid: if grid.is_empty() {
                keep_grid
            } else {
                String::try_from(grid).unwrap_or_default()
            },
            snr,
            freq,
            dt,
            slot_ms,
        };
        match self.stations.iter().position(|x| x.call.as_str() == from) {
            Some(i) => self.stations[i] = s,
            None => {
                if self.stations.is_full() {
                    // the oldest goes
                    let i = self
                        .stations
                        .iter()
                        .enumerate()
                        .min_by_key(|(_, x)| x.slot_ms)
                        .map_or(0, |(i, _)| i);
                    self.stations.swap_remove(i);
                }
                let _ = self.stations.push(s);
            }
        }
        if !to_pool || matches!(self.role, Role::Off) {
            return;
        }
        let Some((me, _)) = self.me.as_ref() else {
            return;
        };
        if w[0] == "CQ" {
            return;
        }
        if let Some(h) = Heard::parse(me, w[0], w[1], w.get(2).copied().unwrap_or(""), snr)
            && !self
                .heard
                .iter()
                .any(|x| x.from == h.from && x.exchange == h.exchange)
        {
            let _ = self.heard.push(h);
        }
    }

    /// Whether `text` is addressed to this station (the firmware corrects such a decode's SNR at the emit).
    pub fn to_me(&self, text: &str) -> bool {
        let Some((me, _)) = self.me.as_ref() else {
            return false;
        };
        !matches!(self.role, Role::Off)
            && text
                .split_whitespace()
                .next()
                .is_some_and(|c| crate::activator::same_base(strip_hash(c), me))
    }

    /// Slot `slot_ms`'s decodes are in: the decision for the next slot, if it is ours and not decided yet. `now_ns` is UTC; `buffer_ns` the transmitter's play-out
    /// delay (`tx_plan::send_start_ns`); `rate_hz` the rate the frame is sent at (`cut_samples`).
    pub fn slot_done(&mut self, slot_ms: i64, now_ns: i64, buffer_ns: i64, rate_hz: u32) -> Slot {
        if matches!(self.role, Role::Off) {
            return Slot::None;
        }
        let Some(t) = self.timing.decision_for(slot_ms, self.tx_parity) else {
            return Slot::None;
        };
        if self.decided == Some(t) {
            return Slot::None;
        }
        if self
            .timing
            .cut_samples(t, buffer_ns, now_ns, rate_hz)
            .is_none()
        {
            return Slot::TooLate(t);
        }
        self.decided = Some(t);
        let period = self.timing.own_period(t);
        let heard = core::mem::take(&mut self.heard);
        // the settings the running machine was made with: `cq TOKEN` / `cq NNN` live in the CQ machine's config, not in a fresh one made from `me`
        // (`qso.rs` built it fresh, so its `cq POTA` was transmitted as a plain CQ: found by the first closed-loop run on the host, never seen on a board)
        let cfg = match &self.role {
            Role::Off => return Slot::None,
            Role::Cq(a) => a.config().clone(),
            Role::Hunt(h) => h.config().clone(),
        };
        let (tx, logged, phase, stopped, by) = match &mut self.role {
            Role::Off => return Slot::None,
            Role::Cq(a) => {
                let d = a.decide(period, &heard);
                let phase = match d.phase {
                    Phase::Stopped => QsoPhase::Idle,
                    Phase::Cq => QsoPhase::Cq,
                    Phase::Working => QsoPhase::Working,
                    Phase::Done => QsoPhase::Done,
                };
                (
                    d.tx,
                    d.logged,
                    phase,
                    d.phase == Phase::Stopped,
                    QsoRole::Cq,
                )
            }
            Role::Hunt(h) => {
                let d = h.decide(period, &heard);
                let phase = match d.phase {
                    HuntPhase::Idle => QsoPhase::Idle,
                    HuntPhase::Calling => QsoPhase::Calling,
                    HuntPhase::Working => QsoPhase::Working,
                };
                (
                    d.tx,
                    d.logged,
                    phase,
                    d.phase == HuntPhase::Idle,
                    QsoRole::Call,
                )
            }
        };
        if stopped {
            self.role = Role::Off;
        }
        self.phase = phase;
        let armed_left = (tx.is_some() && self.armed > 0).then(|| {
            self.armed -= 1;
            self.armed
        });
        // the activation counts a contact whose closing message went out: a dry run, or what an unarmed machine decides after `disarm`, is not one the partner completed
        if logged.is_some() && armed_left.is_some() {
            self.activation.logged = self.activation.logged.saturating_add(1);
        }
        self.next_tx = tx
            .as_ref()
            .map(|m| String::try_from(m.text(&cfg).as_str()).unwrap_or_default())
            .unwrap_or_default();
        let ctx = self.partner_expectation().and_then(|(his, stage)| {
            let s = self.station(his);
            Some((
                Call::try_from(cfg.my_call.as_str()).ok()?,
                Call::try_from(his).ok()?,
                stage,
                s.map_or(self.txdf, |s| s.freq),
                s.map_or(0.0, |s| s.dt),
            ))
        });
        Slot::Decided(Outcome {
            tx_slot: t,
            tx: tx.map(|m| (m, cfg.clone())),
            logged: logged.map(|rec| Logged {
                rec,
                cfg,
                by,
                sent: armed_left.is_some(),
            }),
            armed_left,
            phase,
            stopped,
            ctx,
        })
    }

    /// A line for the QSO machines; `None` when the command is not theirs (it goes to the settings' parser). `now_ms` is UTC milliseconds; `packs` says whether a call and
    /// grid pack. Ported from `qso.rs`'s `command`, plus `target N` and `reset` (the activation's count, see the module's note).
    ///
    /// `me CALL GRID`, `cq [0|1] [TOKEN|NNN]`, `call CALL`, `stop`, `arm [N]`, `disarm`, `txdf HZ`, `sim TEXT`, `status`, `target N`, `reset`.
    pub fn command(
        &mut self,
        line: &str,
        now_ms: i64,
        packs: Packs,
    ) -> Option<Result<Effect, &'static str>> {
        let line = line.trim();
        let (cmd, arg) = line
            .split_once(' ')
            .map_or((line, ""), |(c, a)| (c, a.trim()));
        let slot_now = now_ms - now_ms.rem_euclid(self.timing.period_ms);
        let r: Result<Effect, &'static str> = match cmd {
            "me" => (|| {
                let mut w = arg.split_whitespace();
                let (Some(c), Some(g), None) = (w.next(), w.next(), w.next()) else {
                    return Err("me: CALL GRID");
                };
                let mut call: Call = Call::new();
                for ch in c.chars() {
                    call.push(ch.to_ascii_uppercase())
                        .map_err(|_| "me: a call of 13 characters at most")?;
                }
                // ASCII only: the grid is cut by bytes below, and a multi-byte character would split (the page lets UTF-8 through)
                if !g.is_ascii() {
                    return Err("me: a 4- or 6-character grid");
                }
                let grid: String<6> =
                    String::try_from(g).map_err(|_| "me: a 4- or 6-character grid")?;
                // a standard call packs with its grid; a `/digit` or compound one has no grid in a message (`CQ CALL`, type 4): the call alone must pack
                if !packs(&call, &grid[..4.min(grid.len())])
                    && !(crate::activator::needs_hash(&call) && packs(&call, ""))
                {
                    return Err("me: a call or grid that does not pack");
                }
                self.me = Some((call, grid));
                self.role = Role::Off;
                self.phase = QsoPhase::Idle;
                self.next_tx.clear();
                Ok(Effect::None)
            })(),
            "cq" => (|| {
                let Some(mut cfg) = self.cfg() else {
                    return Err("cq: me CALL GRID first");
                };
                let mut parity = 1 - self.timing.parity(slot_now);
                for a in arg.split_whitespace() {
                    match a {
                        "0" | "1" => parity = a.parse().unwrap_or(0),
                        t if t.len() == 3 && t.bytes().all(|b| b.is_ascii_digit()) => {
                            cfg.cq = CqModifier::Number(t.parse().unwrap_or(0))
                        }
                        t if (1..=4).contains(&t.len())
                            && t.bytes().all(|b| b.is_ascii_alphabetic()) =>
                        {
                            cfg.cq = CqModifier::Token(
                                String::try_from(t).map_err(|_| "cq: a token of 1-4 letters")?,
                            )
                        }
                        _ => return Err("cq [0|1] [TOKEN (1-4 letters) | NNN]"),
                    }
                }
                // `CQ CALL` of a `/digit` call is type 4 with no room for a modifier (`CQ POTA CALL` is 16 characters of free text)
                if cfg.my_hashed && cfg.cq != CqModifier::None {
                    return Err("cq: a call with /digit has no CQ modifier (it does not pack)");
                }
                // what is left of the target: a CQ machine counts from 0, the activation does not
                if self.activation.target > 0 {
                    if self.activation.logged >= self.activation.target {
                        return Err("cq: the target is reached (reset, or a higher target)");
                    }
                    cfg.target_qsos = self.activation.target - self.activation.logged;
                }
                let mut a = Activator::new(cfg);
                a.start();
                self.role = Role::Cq(a);
                self.phase = QsoPhase::Cq;
                self.tx_parity = parity;
                self.decided = None;
                self.heard.clear();
                self.next_tx.clear();
                Ok(Effect::None)
            })(),
            "call" => (|| {
                let Some(cfg) = self.cfg() else {
                    return Err("call: me CALL GRID first");
                };
                let mut target = String::<13>::new();
                for ch in arg.chars() {
                    target
                        .push(ch.to_ascii_uppercase())
                        .map_err(|_| "call: CALL")?;
                }
                let Some(s) = self.station(&target).cloned() else {
                    return Err("call: not heard in the decodes (sim 'CQ CALL GRID' for a test)");
                };
                let mut h = Hunter::new(cfg);
                if !h.call(&target, &s.grid, s.snr) {
                    return Err("call: a call that does not fit a message");
                }
                self.role = Role::Hunt(h);
                self.phase = QsoPhase::Calling;
                self.tx_parity = 1 - self.timing.parity(s.slot_ms);
                self.decided = None;
                self.heard.clear();
                self.next_tx.clear();
                Ok(Effect::None)
            })(),
            "stop" => {
                self.role = Role::Off;
                self.phase = QsoPhase::Idle;
                self.heard.clear();
                self.next_tx.clear();
                Ok(Effect::Stop)
            }
            "arm" => (|| {
                let n = if arg.is_empty() {
                    ARMED_PERIODS
                } else {
                    arg.parse().map_err(|_| "arm [N]")?
                };
                self.armed = n;
                Ok(Effect::None)
            })(),
            "disarm" => {
                self.armed = 0;
                Ok(Effect::Abort)
            }
            "txdf" => (|| {
                let f: f32 = arg.parse().map_err(|_| "txdf: Hz, 200-2800")?;
                if !(200.0..=2_800.0).contains(&f) {
                    return Err("txdf: Hz, 200-2800");
                }
                self.txdf = f;
                Ok(Effect::None)
            })(),
            "sim" => {
                let df = self.txdf;
                self.decoded(slot_now, arg, -10.0, df, 0.1, true);
                Ok(Effect::None)
            }
            "target" => (|| {
                if matches!(self.role, Role::Cq(_)) {
                    // the running CQ machine took its target when it was made; changing the count under it would show a number it does not act on
                    return Err("target: stop the CQ first");
                }
                self.activation.target = arg
                    .parse()
                    .map_err(|_| "target: N contacts, 0 for no limit")?;
                Ok(Effect::None)
            })(),
            "ref" => (|| {
                let (kind, id) = arg.split_once(' ').unwrap_or((arg, ""));
                if kind.eq_ignore_ascii_case("off") && id.is_empty() {
                    self.reference = None;
                    return Ok(Effect::None);
                }
                let pota = match kind {
                    k if k.eq_ignore_ascii_case("pota") => true,
                    k if k.eq_ignore_ascii_case("sota") => false,
                    _ => return Err("ref: SOTA JA/TK-001, POTA JA-0001, or off"),
                };
                let id = id.trim();
                let mut r = String::<16>::new();
                for ch in id.chars() {
                    if !(ch.is_ascii_alphanumeric() || ch == '/' || ch == '-') {
                        return Err("ref: letters, digits, / and - only");
                    }
                    r.push(ch.to_ascii_uppercase())
                        .map_err(|_| "ref: 16 characters at most")?;
                }
                if r.is_empty() {
                    return Err("ref: SOTA JA/TK-001, POTA JA-0001, or off");
                }
                self.reference = Some(Reference { pota, id: r });
                Ok(Effect::None)
            })(),
            "reset" => {
                if matches!(self.role, Role::Cq(_)) {
                    return Some(Err("reset: stop the CQ first"));
                }
                self.activation.logged = 0;
                Ok(Effect::None)
            }
            "status" => Ok(Effect::None),
            _ => return None,
        };
        Some(r)
    }
}
