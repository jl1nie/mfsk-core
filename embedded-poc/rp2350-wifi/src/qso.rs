// SPDX-License-Identifier: GPL-3.0-only
//! The QSO machines on the board: the CQ side ([`crate::activator`], `cq`) or the caller's side ([`crate::hunter`], `call CALL`), fed the decodes addressed to
//! this station, deciding at the emit's end (before the boundary: `docs/notes/FT8_REPLY_TIMELINE.md` 8.11) what goes out in the next slot when it is ours, and
//! handing the frame to the IC-705 session (`tx.rs`) when **armed**. Unarmed the machines run dry: the decisions are logged and nothing is keyed.
//!
//! **The logic is `crate::session::Session`** (pure, host-tested by `hosttest/mfsk-app-shared`, and the one the Zero 2 W's `apps/portable` runs); this file is what only the
//! board has: the critical-section static around it, the `info!` lines, the frame for the IC-705 session, the decoder's QSO context and the packing of a message into tones.
//!
//! Core 1 calls [`decoded`] for each decode and [`slot_done`] after the emit and after the tail; the host's lines (`cmd_task`) go to [`command`]; core 0's IC-705
//! session takes the frame with [`take_frame`]. The state is one static under the critical section (both cores), held only while the session decides or a
//! command changes it: the lines are written after it is released (a line may wait for the log pipe).
//!
//! The machines' partner and stage set the decoder's QSO context (`config::set_auto_qso`): the AP aims at what the partner is expected to send.

use alloc::string::String as AString;
use core::cell::RefCell;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicBool, Ordering};
use portable_atomic::AtomicI64;

use embassy_sync::blocking_mutex::CriticalSectionMutex;
use heapless::String;
use mfsk_core::ft8::decode_block::{ApContext, ApStage};

use crate::activator::{Config as QCfg, PartnerStage, QsoRecord, TxMsg};
use crate::info;
use crate::session::{Effect, Session, Slot};
use crate::web_ui::{ApRung, QsoPhase, QsoRole, QsoStatus};

/// On the heap, made at boot (`boot`): as a static it was 3.7 KB of `.data` taken from core 0's stack, which an emit's share needs (2026-12-06: the stack
/// guard fired in `core0_help` with it static; core 0 uses 29.6 KB on the IC-705's audio).
static ST: CriticalSectionMutex<RefCell<Option<alloc::boxed::Box<Session>>>> = CriticalSectionMutex::new(RefCell::new(None));

/// The session, under the critical section (made on first use: `boot`, after the heap).
fn with<R>(f: impl FnOnce(&mut Session) -> R) -> R {
    ST.lock(|c| f(c.borrow_mut().get_or_insert_with(|| alloc::boxed::Box::new(Session::new()))))
}

/// Whether a transmission is armed (the web page shows it).
pub fn armed() -> bool {
    with(|st| st.armed() > 0)
}

/// The QSO part of the web status, copied out of the session so that no lock is held while the page is written to a socket.
pub struct QsoCopy {
    role: QsoRole,
    phase: QsoPhase,
    partner: String<13>,
    next_tx: String<40>,
    logged: u16,
    target: u16,
    armed_left: u16,
    ap: ApRung,
}

impl QsoCopy {
    /// Borrowed as the page's status block.
    pub fn status(&self) -> QsoStatus<'_> {
        QsoStatus {
            role: self.role,
            phase: self.phase,
            partner: self.partner.as_str(),
            next_tx: self.next_tx.as_str(),
            logged: self.logged,
            target: self.target,
            armed_left: self.armed_left,
            ap: self.ap,
        }
    }
}

/// The machines' state for the page, one snapshot.
pub fn snapshot() -> QsoCopy {
    with(|st| {
        let q = st.snapshot();
        QsoCopy {
            role: q.role,
            phase: q.phase,
            partner: String::try_from(q.partner).unwrap_or_default(),
            next_tx: String::try_from(q.next_tx).unwrap_or_default(),
            logged: q.logged,
            target: q.target,
            armed_left: q.armed_left,
            ap: q.ap,
        }
    })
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

/// A decode of slot `slot_s` (its text, SNR, frequency, DT): the station remembered, and with `to_pool` a message addressed to this station kept for the
/// next decision. Core 1, at the emit (the emit's decodes, their SNR from the store's baseline) and at the tail (all of the slot's, `to_pool` for the tail's own).
pub fn decoded(slot_s: i64, text: &str, snr: f32, freq: f32, dt: f32, to_pool: bool) {
    with(|st| st.decoded(slot_s * 1000, text, snr, freq, dt, to_pool));
}

/// Whether `text` is addressed to this station (core 1 corrects such a decode's SNR at the emit).
pub fn to_me(text: &str) -> bool {
    with(|st| st.to_me(text))
}

/// Slot `slot_s`'s decodes are in (`tail`: its tail's too): the decision for the next slot, if it is ours and not decided yet. Core 1.
pub fn slot_done(slot_s: i64, tail: bool) {
    let now = crate::ft8::utc_now_ns();
    let o = match with(|st| st.slot_done(slot_s * 1000, now, crate::tx::BUFFER_NS, 8_000)) {
        Slot::None => return,
        // past the frame's start: no decision for this slot (the heard ones wait for the next)
        Slot::TooLate(t) => {
            let (h, m, s) = hms(t / 1000);
            info!("qso: the decision for {:02}{:02}{:02} came too late ({}): nothing sent", h, m, s, if tail { "tail" } else { "emit" });
            return;
        }
        Slot::Decided(o) => o,
    };
    // the session names a slot by its start in ms (FT4's are not whole seconds); this board is FT8's: whole seconds
    let tx_slot = o.tx_slot / 1000;
    let (h, m, s) = hms(tx_slot);
    let txdf = with(|st| st.txdf());
    // the label the old code printed: "call" for any active hunter (its phase is Working as well as Calling), "cq" for the activator
    let calling = with(|st| st.snapshot().role) == QsoRole::Call;
    let phase = match (o.stopped, calling) {
        (true, _) => "stopped",
        (_, true) => "call",
        _ => "cq",
    };
    match &o.tx {
        Some((msg, cfg)) => {
            let text = msg.text(cfg);
            let armed = o.armed_left.is_some();
            if armed && let Some(tones) = tones_of(msg, cfg) {
                TX_SLOT.store(tx_slot, Ordering::Release);
                FRAME.lock(|f| *f.borrow_mut() = Some(Frame { slot_s: tx_slot, tones, f0: txdf, text: text.clone() }));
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
                (now - tx_slot * 1_000_000_000) as f32 / 1e6
            );
            if o.armed_left == Some(0) {
                info!("qso: the armed transmissions are used up: dry from now (arm again to transmit)");
            }
        }
        None => info!("qso {:02}{:02}{:02}: nothing to send ({})", h, m, s, phase),
    }
    if let Some(l) = &o.logged {
        log_qso(&l.rec, &l.cfg);
        if !l.sent {
            info!("qso: that contact's closing message was not keyed (dry): the partner did not receive it");
        }
    }
    // the decoder's QSO context: the partner and what they are expected to send, in their slots (the other parity)
    let par = with(|st| 1 - st.tx_parity());
    let partner = o.ctx.is_some();
    let ap = o.ctx.and_then(|(my, his, stage, f, dt)| {
        let stage = match stage {
            PartnerStage::Calling => ApStage::Calling,
            PartnerStage::Replying => ApStage::Replying,
            PartnerStage::Rogers => ApStage::Rogers,
            PartnerStage::Signoff => ApStage::Signoff,
        };
        let ctx = ApContext::new(my.as_str(), his.as_str(), stage, f, dt)?;
        Some((crate::config::Qso { ctx, my: crate::config::Call::new(my.as_str())?, his: crate::config::Call::new(his.as_str())? }, par))
    });
    // say it when the a-priori rung cannot run for this partner (`ApContext::new` is `None`: a call that does not pack, `/R` beside `/P`), once per QSO
    if with(|st| st.set_ap(partner, ap.is_some())) {
        info!("qso: no a-priori rung for this partner (my call or theirs does not lock): their replies decode without it");
    }
    crate::config::set_auto_qso(ap);
}

/// The 79 tones of a message (`None` if it does not pack).
fn tones_of(m: &TxMsg, cfg: &QCfg) -> Option<[u8; 79]> {
    use mfsk_core::msg::wsjt77::{Pack77Options, pack77_free_text, pack77_message};
    let (a, b, _) = m.fields(cfg);
    // the general packer, not `pack77` (types 1 and 2 only): a `/digit` call sends type 4 (`CQ CALL`, `<HIS> CALL RR73`)
    let bits = if b.is_empty() { pack77_free_text(&a)? } else { pack77_message(m.text(cfg).as_str(), &Pack77Options::new()).ok()?.bits };
    let t = mfsk_core::engine::tx::message_to_tones::<mfsk_core::ft8::Ft8>(&bits);
    t.as_slice().try_into().ok()
}

fn hms(slot_s: i64) -> (i64, i64, i64) {
    let d = slot_s.rem_euclid(86_400);
    (d / 3600, d / 60 % 60, d % 60)
}

/// A logged contact: a `QSO:` line and its ADIF record (`ADIF:`, `pico.sh` appends it to `logs/qso.adi`).
fn log_qso(r: &QsoRecord, cfg: &QCfg) {
    let par = with(|st| st.tx_parity()) as i64;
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

/// Whether a call and grid pack into a message: what `me` asks the codec.
fn packs(call: &str, grid: &str) -> bool {
    use mfsk_core::msg::wsjt77::{Pack77Options, pack77_message};
    // the general packer: a `/digit` call packs as type 4 (`CQ CALL`, no grid), which `pack77` (types 1 and 2) refuses
    pack77_message(alloc::format!("CQ {call} {grid}").trim_end(), &Pack77Options::new()).is_ok()
}

/// A line from the host for the QSO machines; `None` when the command is not theirs (it goes to `config::apply`).
///
/// `me CALL GRID`, `cq [0|1] [TOKEN|NNN]` (the CQ side; the parity of the slots it calls in, by default the next slot's), `call CALL` (the caller's side; the
/// station from the decodes, called in the other parity), `stop`, `arm [N]` (transmit the next N decisions, 10 by default), `disarm`, `txdf HZ`, `sim TEXT` (a
/// decode of TEXT in the slot now, for a test), `status`, `target N` (stop the CQ side after N contacts in all, 0: never), `reset` (the count to 0).
pub fn command(line: &str) -> Option<Result<(), &'static str>> {
    let now_s = crate::ft8::utc_now_ns().div_euclid(1_000_000_000);
    let r = with(|st| st.command(line, now_s * 1000, packs))?;
    let r = r.map(|effect| {
        match effect {
            Effect::None => {}
            Effect::Abort => abort(),
            Effect::Stop => {
                abort();
                crate::config::set_auto_qso(None);
            }
        }
        if let Some(t) = line.trim().strip_prefix("sim ") {
            info!("sim: decoded {} (slot now, -10 dB)", t.trim());
        }
    });
    if r.is_ok() {
        if let Some(call) = line.trim().strip_prefix("me ").and_then(|a| a.split_whitespace().next()) {
            crate::config::set_my_call(call);
        }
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
        "qso: session {} B on the heap (the CQ side {} B, the caller's {} B), a frame {} B; a transmission takes 16 KB of heap for its synthesis (the pulse and the ramps)",
        core::mem::size_of::<Session>(),
        core::mem::size_of::<crate::activator::Activator>(),
        core::mem::size_of::<crate::hunter::Hunter>(),
        core::mem::size_of::<Frame>()
    );
    status();
}

/// The machines' state as one line (`qso: ...`).
pub fn status() {
    let mut l: String<160> = String::new();
    with(|st| {
        let _ = match st.me() {
            Some((c, g)) => write!(l, "qso: me {} {}", c, g),
            None => write!(l, "qso: me (not set: me CALL GRID)"),
        };
        let q = st.snapshot();
        let _ = match q.role {
            QsoRole::Off => write!(l, ", off"),
            QsoRole::Cq => write!(l, ", cq in parity {} ({} logged)", st.tx_parity(), q.logged),
            QsoRole::Call => write!(l, ", calling {} in parity {}", if q.partner.is_empty() { "-" } else { q.partner }, st.tx_parity()),
        };
        if let Some((his, stage)) = st.partner_expectation() {
            let _ = write!(l, ", partner {} ({:?})", his, stage);
        }
        let _ = write!(l, ", tx at {:.0} Hz, ", st.txdf());
        let _ = if st.armed() > 0 { write!(l, "ARMED ({} left)", st.armed()) } else { write!(l, "dry") };
        let _ = write!(l, ", {} stations heard", st.stations_heard());
    });
    info!("{}", l.as_str());
}
