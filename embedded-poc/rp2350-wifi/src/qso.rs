// SPDX-License-Identifier: GPL-3.0-only
//! The QSO machines on the board: the CQ side ([`crate::activator`], `cq`) or the caller's side ([`crate::hunter`], `call CALL`), fed the decodes addressed to
//! this station, deciding at the emit's end (before the boundary: `docs/notes/FT8_REPLY_TIMELINE.md` 8.11) what goes out in the next slot when it is ours, and
//! handing the frame to the IC-705 session (`tx.rs`) when **armed**. Unarmed the machines run dry: the decisions are logged and nothing is keyed.
//!
//! Core 1 calls [`decoded`] for each decode and [`slot_done`] after the emit and after the tail; the host's lines (`cmd_task`) go to [`command`]; core 0's IC-705
//! session takes the frame with [`take_frame`]. The state is one static under the critical section (both cores), held only while a machine decides or a
//! command changes it: the lines are written after it is released (a line may wait for the log pipe).
//!
//! The machines' partner and stage set the decoder's QSO context (`config::set_auto_qso`): the AP aims at what the partner is expected to send.

use alloc::string::String as AString;
use core::cell::RefCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, Ordering};
use portable_atomic::AtomicI64;

use embassy_sync::blocking_mutex::CriticalSectionMutex;
use heapless::{String, Vec};
use mfsk_core::ft8::decode_block::{ApContext, ApStage};

use crate::activator::{Activator, Call, Config as QCfg, CqModifier, Heard, PartnerStage, QsoRecord, TxMsg};
use crate::hunter::Hunter;
use crate::info;
use crate::tx_plan;

/// Our audio frequency unless `txdf` says otherwise.
const TX_DF: f32 = 1_500.0;
/// Transmissions an `arm` allows before the board disarms itself.
const ARMED_PERIODS: u16 = 10;
/// Stations remembered from the decodes (for `call`): the latest of each.
const STATIONS: usize = 32;

#[derive(Clone)]
struct Station {
    call: Call,
    grid: String<6>,
    snr: i8,
    freq: f32,
    dt: f32,
    slot_s: i64,
}

enum Role {
    Off,
    Cq(Activator),
    Hunt(Hunter),
}

struct State {
    me: Option<(Call, String<6>)>,
    role: Role,
    tx_parity: u8,
    txdf: f32,
    /// Transmissions left; 0: dry.
    armed: u16,
    /// Messages addressed to this station since the last decision.
    heard: Vec<Heard, 16>,
    /// The transmit slot last decided for.
    decided: Option<i64>,
    stations: Vec<Station, STATIONS>,
}

impl State {
    const fn new() -> Self {
        Self {
            me: None,
            role: Role::Off,
            tx_parity: 0,
            txdf: TX_DF,
            armed: 0,
            heard: Vec::new(),
            decided: None,
            stations: Vec::new(),
        }
    }

    fn cfg(&self) -> Option<QCfg> {
        self.me.as_ref().map(|(c, g)| QCfg::new(c, g))
    }

    fn station(&self, call: &str) -> Option<&Station> {
        self.stations.iter().find(|s| s.call.as_str() == call)
    }

    fn partner(&self) -> Option<(&str, PartnerStage)> {
        match &self.role {
            Role::Off => None,
            Role::Cq(a) => a.partner_expectation(),
            Role::Hunt(h) => h.partner_expectation(),
        }
    }
}

/// On the heap, made at boot (`boot`): as a static it was 3.7 KB of `.data` taken from core 0's stack, which an emit's share needs (2026-12-06: the stack
/// guard fired in `core0_help` with it static; core 0 uses 29.6 KB on the IC-705's audio).
static ST: CriticalSectionMutex<RefCell<Option<alloc::boxed::Box<State>>>> = CriticalSectionMutex::new(RefCell::new(None));

/// The machines' state, under the critical section (made on first use: `boot`, after the heap).
/// Whether a transmission is armed (the web page shows it).
pub fn armed() -> bool {
    with(|st| st.armed > 0)
}

fn with<R>(f: impl FnOnce(&mut State) -> R) -> R {
    ST.lock(|c| f(c.borrow_mut().get_or_insert_with(|| alloc::boxed::Box::new(State::new()))))
}

/// A transmission for the IC-705 session: slot, tones, audio frequency, the text (for its lines).
pub struct Frame {
    pub slot_s: i64,
    pub tones: [u8; 79],
    pub f0: f32,
    pub text: String<40>,
}
static FRAME: CriticalSectionMutex<RefCell<Option<Frame>>> = CriticalSectionMutex::new(RefCell::new(None));
/// The slot being transmitted (armed): the slotter does not decode it (its audio is our transmission). `i64::MIN`: none.
pub static TX_SLOT: AtomicI64 = AtomicI64::new(i64::MIN);
/// `stop` / `disarm`: the session drops the frame on the air and unkeys.
pub static ABORT: AtomicBool = AtomicBool::new(false);

/// The frame for the session, once.
pub fn take_frame() -> Option<Frame> {
    FRAME.lock(|f| f.borrow_mut().take())
}

/// Whether the slot starting at `b_s` is being transmitted.
pub fn keyed_slot(b_s: i64) -> bool {
    TX_SLOT.load(Ordering::Acquire) == b_s
}

fn strip_hash(c: &str) -> &str {
    c.strip_prefix('<').and_then(|x| x.strip_suffix('>')).unwrap_or(c)
}

fn is_grid4(s: &str) -> bool {
    let b = s.as_bytes();
    b.len() == 4 && (b'A'..=b'R').contains(&b[0]) && (b'A'..=b'R').contains(&b[1]) && b[2].is_ascii_digit() && b[3].is_ascii_digit() && s != "RR73"
}

/// A decode of slot `slot_s` (its text, SNR, frequency, DT): the station remembered, and with `to_pool` a message addressed to this station kept for the
/// next decision. Core 1, at the emit (the emit's decodes, their SNR from the store's baseline) and at the tail (all of the slot's, `to_pool` for the tail's own).
pub fn decoded(slot_s: i64, text: &str, snr: f32, freq: f32, dt: f32, to_pool: bool) {
    let mut w: Vec<&str, 6> = Vec::new();
    for t in text.split_whitespace() {
        if w.push(t).is_err() {
            break;
        }
    }
    if w.len() < 2 {
        return;
    }
    let snr = libm::roundf(snr).clamp(-50.0, 49.0) as i8;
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
        (w[1], w.get(2).copied().filter(|g| is_grid4(g)).unwrap_or(""))
    };
    let from = strip_hash(from);
    if from == "..." || from.is_empty() {
        return;
    }
    with(|st| {
        let Ok(call) = Call::try_from(from) else { return };
        let keep_grid = st.station(from).map(|s| s.grid.clone()).unwrap_or_default();
        let s = Station {
            call,
            grid: if grid.is_empty() { keep_grid } else { String::try_from(grid).unwrap_or_default() },
            snr,
            freq,
            dt,
            slot_s,
        };
        match st.stations.iter().position(|x| x.call.as_str() == from) {
            Some(i) => st.stations[i] = s,
            None => {
                if st.stations.is_full() {
                    // the oldest goes
                    let i = st.stations.iter().enumerate().min_by_key(|(_, x)| x.slot_s).map_or(0, |(i, _)| i);
                    st.stations.swap_remove(i);
                }
                let _ = st.stations.push(s);
            }
        }
        if !to_pool || matches!(st.role, Role::Off) {
            return;
        }
        let Some((me, _)) = st.me.as_ref() else { return };
        if w[0] == "CQ" {
            return;
        }
        if let Some(h) = Heard::parse(me, w[0], w[1], w.get(2).copied().unwrap_or(""), snr)
            && !st.heard.iter().any(|x| x.from == h.from && x.exchange == h.exchange)
        {
            let _ = st.heard.push(h);
        }
    });
}

/// Whether `text` is addressed to this station (core 1 corrects such a decode's SNR at the emit).
pub fn to_me(text: &str) -> bool {
    with(|st| {
        let Some((me, _)) = st.me.as_ref() else { return false };
        !matches!(st.role, Role::Off) && text.split_whitespace().next().is_some_and(|c| crate::activator::same_base(strip_hash(c), me))
    })
}

/// What a decision produced, for the lines and the frame (made outside the lock).
struct Outcome {
    tx_slot: i64,
    tx: Option<(TxMsg, QCfg)>,
    logged: Option<(QsoRecord, QCfg)>,
    armed_left: Option<u16>,
    phase: &'static str,
    ctx: Option<(Call, Call, PartnerStage, f32, f32)>,
}

/// Slot `slot_s`'s decodes are in (`tail`: its tail's too): the decision for the next slot, if it is ours and not decided yet. Core 1.
pub fn slot_done(slot_s: i64, tail: bool) {
    let now = crate::ft8::utc_now_ns();
    let o = with(|st| {
        if matches!(st.role, Role::Off) {
            return None;
        }
        let t = tx_plan::decision_for(slot_s, st.tx_parity)?;
        if st.decided == Some(t) {
            return None;
        }
        if tx_plan::cut_samples(t, crate::tx::BUFFER_NS, now, 8_000).is_none() {
            // past the frame's start: no decision for this slot (the heard ones wait for the next)
            return Some(Err(t));
        }
        st.decided = Some(t);
        let period = tx_plan::own_period(t);
        let heard = core::mem::take(&mut st.heard);
        let cfg = st.cfg()?;
        let (tx, logged, phase) = match &mut st.role {
            Role::Off => return None,
            Role::Cq(a) => {
                let d = a.decide(period, &heard);
                (d.tx, d.logged, if d.phase == crate::activator::Phase::Stopped { "stopped" } else { "cq" })
            }
            Role::Hunt(h) => {
                let d = h.decide(period, &heard);
                (d.tx, d.logged, if d.phase == crate::hunter::HuntPhase::Idle { "stopped" } else { "call" })
            }
        };
        if phase == "stopped" {
            st.role = Role::Off;
        }
        let armed_left = (tx.is_some() && st.armed > 0).then(|| {
            st.armed -= 1;
            st.armed
        });
        let ctx = st.partner().and_then(|(his, stage)| {
            let s = st.station(his);
            Some((Call::try_from(cfg.my_call.as_str()).ok()?, Call::try_from(his).ok()?, stage, s.map_or(st.txdf, |s| s.freq), s.map_or(0.0, |s| s.dt)))
        });
        Some(Ok(Outcome { tx_slot: t, tx: tx.map(|m| (m, cfg.clone())), logged: logged.map(|l| (l, cfg)), armed_left, phase, ctx }))
    });
    let o = match o {
        None => return,
        Some(Err(t)) => {
            let (h, m, s) = hms(t);
            info!("qso: the decision for {:02}{:02}{:02} came too late ({}): nothing sent", h, m, s, if tail { "tail" } else { "emit" });
            return;
        }
        Some(Ok(o)) => o,
    };
    let (h, m, s) = hms(o.tx_slot);
    let txdf = with(|st| st.txdf);
    match &o.tx {
        Some((msg, cfg)) => {
            let text = msg.text(cfg);
            let armed = o.armed_left.is_some();
            if armed && let Some(tones) = tones_of(msg, cfg) {
                TX_SLOT.store(o.tx_slot, Ordering::Release);
                FRAME.lock(|f| *f.borrow_mut() = Some(Frame { slot_s: o.tx_slot, tones, f0: txdf, text: text.clone() }));
            }
            info!(
                "tx {:02}{:02}{:02} {:4.0} Hz {} ({}{}; decided at the {} {:+.0} ms)",
                h,
                m,
                s,
                txdf,
                text.as_str(),
                if armed { "armed, " } else { "dry" },
                o.armed_left.map_or(AString::new(), |n| alloc::format!("{} left", n)),
                if tail { "tail" } else { "emit" },
                (now - o.tx_slot * 1_000_000_000) as f32 / 1e6
            );
            if o.armed_left == Some(0) {
                info!("qso: the armed transmissions are used up: dry from now (arm again to transmit)");
            }
        }
        None => info!("qso {:02}{:02}{:02}: nothing to send ({})", h, m, s, o.phase),
    }
    if let Some((r, cfg)) = &o.logged {
        log_qso(r, cfg);
    }
    // the decoder's QSO context: the partner and what they are expected to send, in their slots (the other parity)
    let par = with(|st| 1 - st.tx_parity);
    crate::config::set_auto_qso(o.ctx.and_then(|(my, his, stage, f, dt)| {
        let stage = match stage {
            PartnerStage::Calling => ApStage::Calling,
            PartnerStage::Replying => ApStage::Replying,
            PartnerStage::Rogers => ApStage::Rogers,
            PartnerStage::Signoff => ApStage::Signoff,
        };
        let ctx = ApContext::new(my.as_str(), his.as_str(), stage, f, dt)?;
        Some((crate::config::Qso { ctx, my: crate::config::Call::new(my.as_str())?, his: crate::config::Call::new(his.as_str())? }, par))
    }));
}

/// The 79 tones of a message (`None` if it does not pack).
fn tones_of(m: &TxMsg, cfg: &QCfg) -> Option<[u8; 79]> {
    use mfsk_core::msg::wsjt77::{pack77, pack77_free_text};
    let (a, b, c) = m.fields(cfg);
    let bits = if b.is_empty() { pack77_free_text(&a)? } else { pack77(&a, &b, &c)? };
    let t = mfsk_core::engine::tx::message_to_tones::<mfsk_core::ft8::Ft8>(&bits);
    t.as_slice().try_into().ok()
}

fn hms(slot_s: i64) -> (i64, i64, i64) {
    let d = slot_s.rem_euclid(86_400);
    (d / 3600, d / 60 % 60, d % 60)
}

/// A logged contact: a `QSO:` line and its ADIF record (`ADIF:`, `pico.sh` appends it to `logs/qso.adi`).
fn log_qso(r: &QsoRecord, cfg: &QCfg) {
    let par = with(|st| st.tx_parity) as i64;
    let unix = |p: u32| p as i64 * 30 + par * 15;
    let hz = crate::icom::RADIO_HZ.load(Ordering::Relaxed);
    let dial = if hz != 0 { Some(hz as u64) } else { crate::config::get().dial_set.then(|| crate::config::get().dial as u64) };
    let q = crate::adif::Qso {
        call: &r.call,
        grid: &r.grid,
        mode: "FT8",
        rst_sent: r.rst_sent,
        rst_rcvd: r.rst_rcvd,
        on_unix: unix(r.on_period),
        off_unix: unix(r.off_period) + 15,
        dial_hz: dial,
        my_call: &cfg.my_call,
        my_grid: &cfg.my_grid,
        my_sota_ref: None,
        my_pota_ref: None,
    };
    info!(
        "QSO: {} {} sent {:+03} rcvd {} at {} Hz",
        r.call.as_str(),
        r.grid.as_str(),
        r.rst_sent,
        r.rst_rcvd.map_or(AString::from("-"), |v| alloc::format!("{:+03}", v)),
        dial.unwrap_or(0)
    );
    // the file's header too, each time (`pico.sh` writes it only into a new `logs/qso.adi`)
    for l in crate::adif::header(q.off_unix).lines() {
        info!("ADIFH: {}", l);
    }
    info!("ADIF: {}", crate::adif::record(&q).trim_end());
}

/// A line from the host for the QSO machines; `None` when the command is not theirs (it goes to `config::apply`).
///
/// `me CALL GRID`, `cq [0|1] [TOKEN|NNN]` (the CQ side; the parity of the slots it calls in, by default the next slot's), `call CALL` (the caller's side; the
/// station from the decodes, called in the other parity), `stop`, `arm [N]` (transmit the next N decisions, 10 by default), `disarm`, `txdf HZ`, `sim TEXT` (a
/// decode of TEXT in the slot now, for a test), `status`.
pub fn command(line: &str) -> Option<Result<(), &'static str>> {
    let line = line.trim();
    let (cmd, arg) = line.split_once(' ').map_or((line, ""), |(c, a)| (c, a.trim()));
    let now_s = crate::ft8::utc_now_ns().div_euclid(1_000_000_000);
    let slot_now = now_s - now_s.rem_euclid(15);
    let r = match cmd {
        "me" => with(|st| {
            let mut w = arg.split_whitespace();
            let (Some(c), Some(g), None) = (w.next(), w.next(), w.next()) else { return Err("me: CALL GRID") };
            let mut call: Call = Call::new();
            for ch in c.chars() {
                call.push(ch.to_ascii_uppercase()).map_err(|_| "me: a call of 13 characters at most")?;
            }
            let grid: String<6> = String::try_from(g).map_err(|_| "me: a 4- or 6-character grid")?;
            if mfsk_core::msg::wsjt77::pack77("CQ", &call, &grid[..4.min(grid.len())]).is_none() {
                return Err("me: a call or grid that does not pack");
            }
            st.me = Some((call, grid));
            st.role = Role::Off;
            Ok(())
        }),
        "cq" => with(|st| {
            let Some(mut cfg) = st.cfg() else { return Err("cq: me CALL GRID first") };
            let mut parity = 1 - tx_plan::parity(slot_now);
            for a in arg.split_whitespace() {
                match a {
                    "0" | "1" => parity = a.parse().unwrap_or(0),
                    t if t.len() == 3 && t.bytes().all(|b| b.is_ascii_digit()) => cfg.cq = CqModifier::Number(t.parse().unwrap_or(0)),
                    t if (1..=4).contains(&t.len()) && t.bytes().all(|b| b.is_ascii_alphabetic()) => {
                        cfg.cq = CqModifier::Token(String::try_from(t).map_err(|_| "cq: a token of 1-4 letters")?)
                    }
                    _ => return Err("cq [0|1] [TOKEN (1-4 letters) | NNN]"),
                }
            }
            let mut a = Activator::new(cfg);
            a.start();
            st.role = Role::Cq(a);
            st.tx_parity = parity;
            st.decided = None;
            st.heard.clear();
            Ok(())
        }),
        "call" => with(|st| {
            let Some(cfg) = st.cfg() else { return Err("call: me CALL GRID first") };
            let mut target = String::<13>::new();
            for ch in arg.chars() {
                target.push(ch.to_ascii_uppercase()).map_err(|_| "call: CALL")?;
            }
            let Some(s) = st.station(&target).cloned() else { return Err("call: not heard in the decodes (sim 'CQ CALL GRID' for a test)") };
            let mut h = Hunter::new(cfg);
            if !h.call(&target, &s.grid, s.snr) {
                return Err("call: a call that does not fit a message");
            }
            st.role = Role::Hunt(h);
            st.tx_parity = 1 - tx_plan::parity(s.slot_s);
            st.decided = None;
            st.heard.clear();
            Ok(())
        }),
        "stop" => {
            with(|st| {
                st.role = Role::Off;
                st.heard.clear();
            });
            abort();
            crate::config::set_auto_qso(None);
            Ok(())
        }
        "arm" => with(|st| {
            let n = if arg.is_empty() { ARMED_PERIODS } else { arg.parse().map_err(|_| "arm [N]")? };
            st.armed = n;
            Ok(())
        }),
        "disarm" => {
            with(|st| st.armed = 0);
            abort();
            Ok(())
        }
        "txdf" => with(|st| {
            let f: f32 = arg.parse().map_err(|_| "txdf: Hz, 200-2800")?;
            if !(200.0..=2_800.0).contains(&f) {
                return Err("txdf: Hz, 200-2800");
            }
            st.txdf = f;
            Ok(())
        }),
        "sim" => {
            let df = with(|st| st.txdf);
            decoded(slot_now, arg, -10.0, df, 0.1, true);
            info!("sim: decoded {} (slot now, -10 dB)", arg);
            Ok(())
        }
        "status" => Ok(()),
        _ => return None,
    };
    if r.is_ok() {
        status();
    }
    Some(r)
}

/// `stop` / `disarm`: no frame waits, the one on the air (if any) is dropped and the radio unkeyed by the session.
fn abort() {
    FRAME.lock(|f| *f.borrow_mut() = None);
    TX_SLOT.store(i64::MIN, Ordering::Release);
    ABORT.store(true, Ordering::Release);
}

/// At boot: the machines' static size (budgeted from `size_of`, not guessed) and their state.
pub fn boot() {
    info!(
        "qso: state {} B static (the CQ side {} B, the caller's {} B), a frame {} B; a transmission takes 16 KB of heap for its synthesis (the pulse and the ramps)",
        core::mem::size_of::<State>(),
        core::mem::size_of::<Activator>(),
        core::mem::size_of::<Hunter>(),
        core::mem::size_of::<Frame>()
    );
    status();
}

/// The machines' state as one line (`qso: ...`).
pub fn status() {
    let mut l: String<160> = String::new();
    with(|st| {
        let _ = match &st.me {
            Some((c, g)) => write!(l, "qso: me {} {}", c.as_str(), g.as_str()),
            None => write!(l, "qso: me (not set: me CALL GRID)"),
        };
        let _ = match &st.role {
            Role::Off => write!(l, ", off"),
            Role::Cq(a) => write!(l, ", cq in parity {} ({} logged)", st.tx_parity, a.logged()),
            Role::Hunt(h) => write!(l, ", calling {} in parity {}", h.target().unwrap_or("-"), st.tx_parity),
        };
        if let Some((his, stage)) = st.partner() {
            let _ = write!(l, ", partner {} ({:?})", his, stage);
        }
        let _ = write!(l, ", tx at {:.0} Hz, ", st.txdf);
        let _ = if st.armed > 0 { write!(l, "ARMED ({} left)", st.armed) } else { write!(l, "dry") };
        let _ = write!(l, ", {} stations heard", st.stations.len());
    });
    info!("{}", l.as_str());
}
