// SPDX-License-Identifier: GPL-3.0-only
//! The slot path: audio in, decodes out, the QSO machines decide, a frame is recorded for the transmitter.
//!
//! **One thread, and it waits for nothing but the clock.** Its inputs are the audio source and a bounded command queue read with `try_recv` between chunks; its outputs are
//! decisions and `try_send`s into the publisher's bounded queue (a full queue drops the display's copy and counts it, never blocks). The HTTP threads, the SD card and a phone
//! that has stopped reading are all on the other side of those queues (`docs/notes/ZERO2W_WEB_UI.md` 4b).
//!
//! A slot is fed to the cells flow in 100 ms chunks as the clock says they arrive, the early emit runs when the store has `EMIT_ROWS` rows, the SIC at 14.0 s and the tail at
//! the slot's end: the order `rp2350-wifi` and `mfsk-serve`'s slot flow run. After the emit and after the tail the decisions for the next slot are taken (`Session::slot_done`).
//! The audio source is a trait and so is the clock: a run on [`VirtualClock`](crate::clock::VirtualClock) takes as long as the decoding does and reads no wall clock.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TrySendError};

use mfsk_app_shared_hosttest::activator::PartnerStage;
use mfsk_app_shared_hosttest::session::{Effect, Logged, Outcome, Session, Slot};
use mfsk_app_shared_hosttest::web_ui::{self, ApRung, QsoPhase, QsoRole, QsoStatus, Status};
use mfsk_app_shared_hosttest::{adif, all_txt};
use mfsk_core::ft8::decode_block::{ApContext, ApStage};
use mfsk_serve::{EMIT_ROWS, Step, Stream};

use crate::air::{Air, Proto, RATE};
use crate::clock::{self, Clock};
use crate::logbook::Logbook;
use crate::tally::{Contact, Counts, Tally};

/// The audio of 100 ms.
const CHUNK: usize = RATE as usize / 10;
/// The wait for a slot in which the operator's commands are taken, ns.
const WAIT_NS: i64 = 60_000_000_000;
const CHUNK_NS: i64 = 100_000_000;
/// The gain's start for a live source before any slot of that parity has been heard: full scale, which never saturates. Measured through the mock IC-705 on a recording whose
/// peak is 32 244 (`191111_110615.wav`, 2026-12-09): an assumed peak of 3 000 decoded 11 of the reference's 20 (the cells' gain shift clipped the loud slot), 12 000, 20 000 and
/// 32 768 each 18 of 20, the same as the recording fed directly. A weak source costs resolution in its first slot of each parity, not decodes; the next slot of the parity uses the peak heard.
const LIVE_PEAK_FIRST: i32 = 32_767;
/// The SIC starts this long into the slot (`PROFILES.md` section 0: 14.0 s on the Zero 2 W).
const SIC_AT_NS: i64 = 14_000_000_000;
/// FT4's early emit and SIC, from the slot's start.
const FT4_EMIT_AT_NS: i64 = 5_900_000_000;
const FT4_SIC_AT_NS: i64 = 6_000_000_000;
/// The transmitter's play-out delay the frame is sent ahead by (`tx_plan::send_start_ns`); the IC-705's network remote asks for 150 ms.
const BUFFER_NS: i64 = 150_000_000;

/// The radio's GPS clock is asked again this often once it has answered, and this often until it has.
const GPS_EVERY_NS: i64 = 600_000_000_000;
const GPS_RETRY_NS: i64 = 60_000_000_000;
/// A clock step of more than this waits until no contact is under way (the slots on either side of it do not join up).
const BIG_STEP_NS: i64 = 500_000_000;
/// Decodes, decisions and transmissions kept in memory ([`Engine::decodes`] and the rest are for the tests and the console; the log on disk is the record).
const HISTORY: usize = 4_096;

/// A command from outside (the web), and where its answer goes.
pub struct CmdReq {
    pub line: String,
    pub reply: SyncSender<Result<String, String>>,
}

/// What the publisher is told.
pub enum Event {
    Row(web_ui::Row),
    Status(StatusOwned),
}

/// [`Status`] with its strings owned, so it can cross the thread boundary.
#[derive(Clone)]
pub struct StatusOwned {
    pub utc_s: u32,
    pub dial_hz: u32,
    pub source: &'static str,
    pub proto: &'static str,
    pub slots: u32,
    pub dropped: u32,
    pub armed: bool,
    pub role: QsoRole,
    pub phase: QsoPhase,
    pub partner: String,
    pub next_tx: String,
    pub logged: u16,
    pub target: u16,
    pub armed_left: u16,
    pub ap: ApRung,
    /// `("SOTA" | "POTA", the reference)`.
    pub reference: Option<(&'static str, String)>,
    /// The programmes' counts under that reference.
    pub counts: Counts,
}

impl StatusOwned {
    pub fn idle() -> Self {
        Self {
            utc_s: 0,
            dial_hz: 0,
            source: "sim",
            proto: "ft8",
            slots: 0,
            dropped: 0,
            armed: false,
            role: QsoRole::Off,
            phase: QsoPhase::Idle,
            partner: String::new(),
            next_tx: String::new(),
            logged: 0,
            target: 0,
            armed_left: 0,
            ap: ApRung::Idle,
            reference: None,
            counts: Counts::default(),
        }
    }

    pub fn status(&self) -> Status<'_> {
        Status {
            utc_s: self.utc_s,
            dial_hz: self.dial_hz,
            source: self.source,
            proto: self.proto,
            slots: self.slots,
            dropped: self.dropped,
            // a host build has no heap arena to report
            heap_kb: 0,
            armed: self.armed,
            qso: QsoStatus {
                role: self.role,
                phase: self.phase,
                partner: &self.partner,
                next_tx: &self.next_tx,
                logged: self.logged,
                target: self.target,
                armed_left: self.armed_left,
                ap: self.ap,
            },
        }
    }
}

/// A frame the transmitter was given.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TxRecord {
    pub slot_ms: i64,
    pub text: String,
    /// Dropped on the air by a `stop` / `disarm` during its slot.
    pub aborted: bool,
}

/// A decision, keyed or dry.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Decision {
    pub slot_ms: i64,
    pub text: String,
    pub keyed: bool,
}

/// When the last received slot's work was done, seconds from its boundary (UTC): what the reply deadline is judged by.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SlotTiming {
    pub slot_ms: i64,
    /// The early emit's rows were out (its decision follows at once).
    pub emit_s: f32,
    pub sic_s: f32,
    /// The tail was done.
    pub end_s: f32,
}

pub struct Engine {
    clock: Box<dyn Clock>,
    air: Box<dyn Air>,
    stream: Stream,
    pub session: Session,
    cmd_rx: Option<Receiver<CmdReq>>,
    events: Option<SyncSender<Event>>,
    stop: Arc<AtomicBool>,
    /// The frame for the transmitter: (slot, text).
    frame: Option<(i64, String)>,
    /// The decoder's QSO context and the parity of the slots it applies to.
    ap: Option<(ApContext, u8)>,
    /// Off: the decoder is never given the QSO's context (for comparing what the AP buys).
    pub ap_enabled: bool,
    pub tx_log: Vec<TxRecord>,
    pub decisions: Vec<Decision>,
    pub logged: Vec<Logged>,
    /// Every decode, in order: (slot, text).
    pub decodes: Vec<(i64, String)>,
    /// The DT (s) of each of `decodes`, in step.
    pub decode_dt: Vec<f32>,
    /// Trim the clock's offset from the median DT of a live source's decodes (`clock::DtTrim`).
    pub dt_trim: bool,
    trim: clock::DtTrim,
    /// What the clock may be moved to: the GPS's value and the trim's limit round it.
    pub discipline: clock::Discipline,
    /// When the GPS is asked next, on the machine's time line.
    gps_next: i64,
    /// The trim is at its limit, said once.
    at_limit: bool,
    /// The last slot's timing, for the bench.
    pub timing: SlotTiming,
    slots: u32,
    dropped: u32,
    dial_hz: u32,
    /// The log on disk, if a directory was given.
    /// The contacts for the SOTA / POTA counts: the log's and this run's.
    tally: Tally,
    log: Option<Logbook>,
    /// FT8 or FT4: the slot's length, the decoder's flow, the messages' encoder.
    proto: Proto,
    /// A live source's slot is not there to take the peak of: the last slot of the same parity's peak sets the decoder's gain (the board's way, `PROFILES.md`).
    live_peak: [i32; 2],
}

fn packs(call: &str, grid: &str) -> bool {
    use mfsk_core::msg::wsjt77::{Pack77Options, pack77_message};
    // the general packer: a `/digit` call packs as type 4 (`CQ CALL`, no grid), which `pack77` (types 1 and 2) refuses
    pack77_message(
        format!("CQ {call} {grid}").trim_end(),
        &Pack77Options::new(),
    )
    .is_ok()
}

impl Engine {
    pub fn new(clock: Box<dyn Clock>, air: Box<dyn Air>) -> Self {
        Self {
            clock,
            air,
            stream: Stream::spawn(),
            session: Session::new(),
            cmd_rx: None,
            events: None,
            stop: Arc::new(AtomicBool::new(false)),
            frame: None,
            ap: None,
            ap_enabled: true,
            tx_log: Vec::new(),
            decisions: Vec::new(),
            logged: Vec::new(),
            decodes: Vec::new(),
            decode_dt: Vec::new(),
            dt_trim: false,
            trim: Default::default(),
            discipline: Default::default(),
            gps_next: i64::MIN,
            at_limit: false,
            timing: Default::default(),
            slots: 0,
            dropped: 0,
            dial_hz: 0,
            log: None,
            tally: Tally::default(),
            proto: Proto::Ft8,
            live_peak: [LIVE_PEAK_FIRST; 2],
        }
    }

    pub fn proto(&self) -> Proto {
        self.proto
    }

    /// Keep the log in this logbook: contacts (ADIF, one file per activation) and every decode and transmission (`ALL.TXT`, one file per day).
    /// The contacts already in its directory are read for the programmes' counts (`tally`).
    pub fn with_logbook(mut self, log: Logbook) -> Self {
        self.tally = Tally::from_logs(log.dir());
        self.log = Some(log);
        self
    }

    pub fn logbook_mut(&mut self) -> Option<&mut Logbook> {
        self.log.as_mut()
    }

    pub fn logbook(&self) -> Option<&Logbook> {
        self.log.as_ref()
    }

    fn dial(&self) -> Option<u64> {
        (self.dial_hz != 0).then_some(self.dial_hz as u64)
    }

    /// Commands come from `rx`, events go to `tx` (both bounded by their creators).
    pub fn attach(&mut self, rx: Receiver<CmdReq>, tx: SyncSender<Event>) {
        self.cmd_rx = Some(rx);
        self.events = Some(tx);
    }

    pub fn stop_flag(&self) -> Arc<AtomicBool> {
        self.stop.clone()
    }

    pub fn now_ns(&self) -> i64 {
        self.clock.now_ns()
    }

    pub fn dropped(&self) -> u32 {
        self.dropped
    }

    fn send(&mut self, e: Event) {
        let Some(tx) = &self.events else { return };
        match tx.try_send(e) {
            Ok(()) => {}
            Err(TrySendError::Full(_)) => self.dropped = self.dropped.saturating_add(1),
            Err(TrySendError::Disconnected(_)) => {}
        }
    }

    /// What the contacts under the set reference are worth to SOTA and POTA now (`tally`).
    pub fn counts(&self) -> Counts {
        self.session.me().map_or(Counts::default(), |(me, _)| {
            self.tally.counts(
                self.clock.now_ns().div_euclid(1_000_000_000),
                me,
                self.session.reference(),
            )
        })
    }

    fn status(&self) -> StatusOwned {
        let q = self.session.snapshot();
        let reference = self.session.reference();
        let counts = self.counts();
        StatusOwned {
            utc_s: (self.clock.now_ns() / 1_000_000_000).rem_euclid(86_400) as u32,
            dial_hz: self.dial_hz,
            source: if self.air.link_up() {
                self.air.name()
            } else {
                "no link"
            },
            proto: self.proto.name(),
            slots: self.slots,
            dropped: self.dropped,
            armed: self.session.armed() > 0,
            role: q.role,
            phase: q.phase,
            partner: q.partner.to_string(),
            next_tx: q.next_tx.to_string(),
            logged: q.logged,
            target: q.target,
            armed_left: q.armed_left,
            ap: q.ap,
            reference: reference.map(|(k, r)| (k, r.to_string())),
            counts,
        }
    }

    fn publish_status(&mut self) {
        let s = self.status();
        self.send(Event::Status(s));
    }

    /// A line from the operator: the session's, or a setting.
    pub fn command(&mut self, line: &str) -> Result<String, String> {
        let now_ms = self.clock.now_ns().div_euclid(1_000_000);
        let period_ms = self.proto.timing().period_ms;
        let r = match self.session.command(line, now_ms, packs) {
            Some(Ok(effect)) => {
                // our own call is a `<CALL>` in a reply from a station whose call goes out as a hash (`/digit`): the decoder resolves it only if it was told
                if line.trim_start().starts_with("me ")
                    && let Some(call) = line.split_whitespace().nth(1)
                {
                    let _ = self.stream.learn(&call.to_ascii_uppercase());
                }
                if matches!(effect, Effect::Abort | Effect::Stop) {
                    // no frame waits, and the one on the air (if any) is dropped
                    self.frame = None;
                    self.air.tx_abort();
                    if let Some(t) = self.tx_log.last_mut()
                        && t.slot_ms == now_ms - now_ms.rem_euclid(period_ms)
                    {
                        t.aborted = true;
                    }
                }
                if matches!(effect, Effect::Stop) {
                    self.ap = None;
                }
                // `reset` starts a new activation: the next contact opens a new ADIF file
                if line.trim() == "reset"
                    && let Some(log) = self.log.as_mut()
                {
                    log.new_activation();
                }
                Ok("ok".to_string())
            }
            Some(Err(e)) => Err(e.to_string()),
            None => self.setting(line),
        };
        self.publish_status();
        r
    }

    /// The settings lines this build has: `show`, `dial`, `proto ft8|ft4`. The rest are the Pico's (`rp2350-wifi/src/config.rs`): a radio's address, a SpyServer, the AP's blind rung.
    fn setting(&mut self, line: &str) -> Result<String, String> {
        let (cmd, arg) = line
            .trim()
            .split_once(' ')
            .map_or((line.trim(), ""), |(c, a)| (c, a.trim()));
        match cmd {
            "show" | "" => Ok("ok".into()),
            "dial" => {
                let hz: u32 = arg
                    .parse()
                    .map_err(|_| "dial: Hz, e.g. dial 7041000".to_string())?;
                // a radio is told first: the displayed dial is the radio's, not what was asked
                self.air.set_dial(hz)?;
                self.dial_hz = hz;
                Ok("ok".into())
            }
            "proto" => {
                let p = Proto::parse(arg).ok_or("proto: ft8 or ft4")?;
                if p == self.proto {
                    return Ok("ok".into());
                }
                // a half-way QSO of one mode means nothing in the other, and the slots of the old grid are not the new one's
                if !matches!(self.session.snapshot().role, QsoRole::Off) {
                    return Err("proto: stop the CQ or the call first".into());
                }
                self.air.set_proto(p)?;
                self.proto = p;
                self.session.set_timing(p.timing());
                self.frame = None;
                self.ap = None;
                Ok("ok".into())
            }
            _ => Err(format!("{cmd}: not on this build")),
        }
    }

    fn drain_commands(&mut self) {
        while let Some(req) = self.cmd_rx.as_ref().and_then(|rx| rx.try_recv().ok()) {
            let r = self.command(&req.line);
            let _ = req.reply.try_send(r);
        }
    }

    /// Rows from a step: remembered, handed to the session, shown.
    fn rows(&mut self, slot_ms: i64, step: &Step, to_pool: bool) {
        let label = self.proto.label();
        for r in &step.rows {
            let dial = self.dial();
            if let Some(log) = self.log.as_mut() {
                let unix = slot_ms.div_euclid(1000);
                log.all_txt(
                    unix,
                    &all_txt::rx_line(
                        unix,
                        dial,
                        label,
                        r.snr_db.round() as i32,
                        r.dt_sec,
                        r.freq_hz.round() as i32,
                        &r.text,
                    ),
                );
            }
            self.session
                .decoded(slot_ms, &r.text, r.snr_db, r.freq_hz, r.dt_sec, to_pool);
            self.decodes.push((slot_ms, r.text.clone()));
            self.decode_dt.push(r.dt_sec);
            if self.dt_trim
                && self.air.live()
                && self.air.timed()
                && let Some(from) = clock::sender(&r.text)
            {
                self.trim.push(from, r.dt_sec - self.proto.dt_bias());
            }
            let row = web_ui::Row::new(
                slot_ms.div_euclid(1000).rem_euclid(86_400) as u32,
                r.snr_db.round().clamp(-50.0, 49.0) as i8,
                (r.dt_sec * 100.0).round().clamp(-32_768.0, 32_767.0) as i16,
                r.freq_hz.round().clamp(0.0, 65_535.0) as u16,
                r.place != "emit",
                &r.text,
            );
            self.send(Event::Row(row));
        }
    }

    /// A contact into the ADIF file, if the closing message went out: a contact decided while dry or after a halt was never completed with the partner, and is not a QSO to log.
    fn write_contact(&mut self, l: &Logged) {
        if !l.sent {
            if self.log.is_some() {
                eprintln!(
                    "logbook: {} not written: its closing message was not sent",
                    l.rec.call.as_str()
                );
            }
            return;
        }
        let t = self.proto.timing();
        let par = self.session.tx_parity() as i64;
        // an own period is two slots: the own slot of period `p` starts at 2p slots (+ 1 for the odd parity); ms, then whole seconds
        let start_ms = |p: u32| p as i64 * 2 * t.period_ms + par * t.period_ms;
        let reference = self.session.reference();
        let hz = (self.dial_hz != 0).then_some(self.dial_hz as u64);
        let on_unix = start_ms(l.rec.on_period).div_euclid(1000);
        self.tally.push(Contact {
            call: l.rec.call.as_str().into(),
            band: hz.and_then(adif::band_for_hz).unwrap_or("").into(),
            mode: self.proto.label().into(),
            on_unix,
            my_call: l.cfg.my_call.as_str().into(),
            reference: reference.map(|(k, r)| (k.into(), r.into())),
        });
        let Some(log) = self.log.as_mut() else { return };
        log.contact(&adif::Qso {
            call: l.rec.call.as_str(),
            grid: l.rec.grid.as_str(),
            mode: self.proto.label(),
            rst_sent: l.rec.rst_sent,
            rst_rcvd: l.rec.rst_rcvd,
            on_unix,
            off_unix: (start_ms(l.rec.off_period) + t.period_ms).div_euclid(1000),
            dial_hz: hz,
            my_call: l.cfg.my_call.as_str(),
            my_grid: l.cfg.my_grid.as_str(),
            my_sota_ref: reference.filter(|r| r.0 == "SOTA").map(|r| r.1),
            my_pota_ref: reference.filter(|r| r.0 == "POTA").map(|r| r.1),
        });
    }

    /// The decisions for the slot after `slot_ms`, if it is ours.
    fn decide(&mut self, slot_ms: i64) {
        match self
            .session
            .slot_done(slot_ms, self.clock.now_ns(), BUFFER_NS, RATE)
        {
            Slot::None => {}
            Slot::TooLate(t) => {
                eprintln!("qso: the decision for slot {t} came too late: nothing sent")
            }
            Slot::Decided(o) => self.apply(o),
        }
        self.publish_status();
    }

    fn apply(&mut self, o: Outcome) {
        if let Some((msg, cfg)) = &o.tx {
            let text = msg.text(cfg).to_string();
            let keyed = o.armed_left.is_some();
            self.decisions.push(Decision {
                slot_ms: o.tx_slot,
                text: text.clone(),
                keyed,
            });
            if keyed {
                self.frame = Some((o.tx_slot, text));
            }
        }
        if let Some(l) = o.logged {
            self.write_contact(&l);
            self.logged.push(l);
        }
        // the decoder's QSO context: the partner and what they are expected to send, in their slots (the other parity)
        let par = 1 - self.session.tx_parity();
        let partner = o.ctx.is_some();
        self.ap = o.ctx.and_then(|(my, his, stage, f, dt)| {
            let stage = match stage {
                PartnerStage::Calling => ApStage::Calling,
                PartnerStage::Replying => ApStage::Replying,
                PartnerStage::Rogers => ApStage::Rogers,
                PartnerStage::Signoff => ApStage::Signoff,
            };
            Some((
                ApContext::new(my.as_str(), his.as_str(), stage, f, dt)?,
                par,
            ))
        });
        // the rung is off for a partner whose call does not lock: say it once per QSO
        if self.session.set_ap(partner, self.ap.is_some()) {
            eprintln!(
                "qso: no a-priori rung for this partner (my call or theirs does not lock): their replies decode without it"
            );
        }
    }

    /// A QSO context is set: the decoder is aimed at the partner in their slots.
    pub fn ap_active(&self) -> bool {
        self.ap.is_some()
    }

    /// One slot, from its boundary to its end.
    pub fn step_slot(&mut self, slot_ms: i64) {
        let t0 = slot_ms * 1_000_000;
        // the wait can be a slot and more (the first one, or after a step of the clock): the operator is answered in it, STOP above all
        self.clock.wait_until(t0 - WAIT_NS);
        while self.clock.now_ns() < t0 {
            self.clock
                .wait_until((self.clock.now_ns() + CHUNK_NS).min(t0));
            self.drain_commands();
        }
        self.drain_commands();
        cap(&mut self.tx_log);
        cap(&mut self.decisions);
        cap(&mut self.decodes);
        cap(&mut self.decode_dt);
        cap(&mut self.logged);
        if let Some((_, text)) = self.frame.take_if(|(s, _)| *s == slot_ms) {
            // our transmission: the slot's audio is our own, nothing is decoded. Time passes in chunks so a Halt is seen.
            self.tx_log.push(TxRecord {
                slot_ms,
                text: text.clone(),
                aborted: false,
            });
            // a radio keys and plays now; the simulation hears us at the slot's end (`transmitted`)
            let started = self
                .air
                .tx_start(slot_ms, &text, self.proto, self.session.txdf());
            let (dial, df) = (self.dial(), self.session.txdf().round() as i32);
            let (unix, label) = (slot_ms.div_euclid(1000), self.proto.label());
            if let Err(e) = started {
                eprintln!("slot {slot_ms}: not sent: {e}");
                if let Some(t) = self.tx_log.last_mut() {
                    t.aborted = true;
                }
            } else if let Some(log) = self.log.as_mut() {
                log.all_txt(unix, &all_txt::tx_line(unix, dial, label, df, &text));
            }
            for i in 1..=(self.proto.timing().period_ms / 100) {
                self.clock.wait_until(t0 + i * CHUNK_NS);
                self.drain_commands();
            }
            // heard on the other side only if it was not cut: a frame dropped mid-slot is not a decodable message
            if self
                .tx_log
                .last()
                .is_some_and(|t| t.slot_ms == slot_ms && !t.aborted)
            {
                self.air.transmitted(slot_ms, &text);
            }
        } else {
            if self.air.live() && clock::raw_ns() >= self.gps_next && self.air.gps_start() {
                // (moved on again when the answer is in)
                self.gps_next = clock::raw_ns() + GPS_RETRY_NS;
            }
            self.receive(slot_ms);
        }
        if let Some(e) = self.air.take_error() {
            eprintln!("slot {slot_ms}: radio: {e}");
        }
        self.air.slot_over(slot_ms);
        self.keep_time();
        self.slots += 1;
        self.publish_status();
    }

    fn receive(&mut self, slot_ms: i64) {
        let t0 = slot_ms * 1_000_000;
        let live = self.air.live();
        let par = self.proto.timing().parity(slot_ms) as usize;
        let audio = if live {
            Vec::new()
        } else {
            self.air.slot(slot_ms)
        };
        let peak = if live {
            self.live_peak[par]
        } else {
            audio.iter().map(|&s| (s as i32).abs()).max().unwrap_or(0)
        };
        let n_chunks = if live {
            self.proto.slot_samples() / CHUNK
        } else {
            audio.len().div_ceil(CHUNK)
        };
        let mut seen_peak = 0i32;
        let qso = self
            .ap
            .as_ref()
            .filter(|_| self.ap_enabled)
            .filter(|(_, par)| *par == self.proto.timing().parity(slot_ms))
            .map(|(c, _)| *c);
        let ft4 = self.proto == Proto::Ft4;
        // FT4's flow has no QSO context (`slot_open`: qso is FT8's only)
        if let Err(e) = self
            .stream
            .open(peak, ft4, false, if ft4 { None } else { qso })
        {
            eprintln!("slot {slot_ms}: open: {e}");
            return;
        }
        let (mut emitted, mut sicced) = (false, false);
        let mut timing = SlotTiming {
            slot_ms,
            ..Default::default()
        };
        let since = |c: &dyn Clock| (c.now_ns() - t0) as f32 / 1e9;
        for i in 0..n_chunks {
            let t = t0 + (i as i64 + 1) * CHUNK_NS;
            // a live source arrives with the clock: the read waits for it; a recorded one is paced by the clock
            let chunk: Vec<i16> = if live {
                self.air.chunk(slot_ms, CHUNK)
            } else {
                self.clock.wait_until(t);
                audio[i * CHUNK..((i + 1) * CHUNK).min(audio.len())].to_vec()
            };
            self.drain_commands();
            seen_peak = seen_peak.max(chunk.iter().map(|&s| (s as i32).abs()).max().unwrap_or(0));
            let st = match self.stream.feed(chunk) {
                Ok(st) => st,
                Err(e) => {
                    eprintln!("slot {slot_ms}: feed: {e}");
                    return;
                }
            };
            // FT8: the early emit when the store has its rows. FT4: at 5.9 s, the SIC at 6.0 s (`apps/serve/tests/serve.rs`, the FT4 SIC test: the figures FT4's flow was measured with)
            let ready = if ft4 {
                t - t0 >= FT4_EMIT_AT_NS
            } else {
                st.filled_rows >= EMIT_ROWS
            };
            if !emitted && ready {
                emitted = true;
                match self.stream.emit() {
                    Ok(step) => self.rows(slot_ms, &step, true),
                    Err(e) => eprintln!("slot {slot_ms}: emit: {e}"),
                }
                timing.emit_s = since(&*self.clock);
                self.decide(slot_ms);
            }
            if emitted && !sicced && t - t0 >= if ft4 { FT4_SIC_AT_NS } else { SIC_AT_NS } {
                sicced = true;
                match self.stream.sic(true) {
                    Ok(step) => self.rows(slot_ms, &step, true),
                    Err(e) => eprintln!("slot {slot_ms}: sic: {e}"),
                }
                timing.sic_s = since(&*self.clock);
            }
        }
        match self.stream.finish() {
            Ok(step) => self.rows(slot_ms, &step, true),
            Err(e) => eprintln!("slot {slot_ms}: finish: {e}"),
        }
        timing.end_s = since(&*self.clock);
        self.timing = timing;
        if live && seen_peak > 0 {
            self.live_peak[par] = seen_peak;
        }
        self.apply_dt_trim();
        self.decide(slot_ms);
    }

    /// The clock's offset moved by what the slot's decodes say of it (`clock::DtTrim`), within the GPS's limit (`clock::Discipline`). A signal at DT +d in our grid means our clock
    /// is d ahead of the stations': the offset goes down by d.
    fn apply_dt_trim(&mut self) {
        let min = if self.discipline.has_gps() {
            clock::DtTrim::MIN_GPS
        } else {
            clock::DtTrim::MIN
        };
        let Some(c) = self.trim.take(min) else { return };
        let t = self
            .discipline
            .trim((c as f64 * 1e9) as i64, clock::raw_ns());
        let limited = t.refused_ns > 0;
        if !limited {
            eprintln!(
                "clock: the band's median DT says {c:+.3} s; offset now {:+.3} s",
                t.offset_ns as f64 / 1e9
            );
        } else if !self.at_limit {
            eprintln!(
                "clock: the band's DTs ask for {:.2} s more than the GPS allows: the clock stays {:+.2} s from the GPS's. If this holds on a busy band, the radio's GPS time is late: \
                 measure it and give --gps-lag-ms",
                t.refused_ns as f64 / 1e9,
                self.discipline.trimmed_ns().unwrap_or(0) as f64 / 1e9
            );
        }
        self.at_limit = limited;
    }

    /// A GPS value (`clock::sync_gps`): the start's, or one the air found while the engine ran.
    pub fn gps_synced(&mut self, g: &clock::GpsSync) {
        let raw = clock::raw_ns();
        let before = clock::offset_ns();
        let first = !self.discipline.has_gps();
        if first
            && (g.offset_ns - before).abs() > BIG_STEP_NS
            && matches!(
                self.session.snapshot().phase,
                QsoPhase::Working | QsoPhase::Calling
            )
        {
            // the radio got its fix in the middle of a contact: the step waits for its end
            self.gps_next = raw + GPS_RETRY_NS;
            return;
        }
        match self.discipline.sync(g, raw) {
            clock::Synced::Taken(off) => {
                self.gps_next = raw + if g.sharp { GPS_EVERY_NS } else { GPS_RETRY_NS };
                if (off - before).abs() > DEAD_NS {
                    self.trim.clear();
                }
                if (off - before).abs() > BIG_STEP_NS {
                    // the slot a frame waits for is no longer coming
                    self.frame = None;
                }
                eprintln!(
                    "clock: the radio's GPS: offset {:+.3} s ({:+.3} s from before; +-{:.3} s, {} reads)",
                    off as f64 / 1e9,
                    (off - before) as f64 / 1e9,
                    g.err_ns as f64 / 1e9,
                    g.reads
                );
            }
            clock::Synced::Coarse => self.gps_next = raw + GPS_RETRY_NS,
            clock::Synced::Doubted { by_ns } => {
                self.gps_next = raw + GPS_RETRY_NS;
                eprintln!(
                    "clock: the radio's GPS says {:+.3} s from its last value: not believed until it says it twice",
                    by_ns as f64 / 1e9
                );
            }
        }
    }

    /// Between slots: the wall clock's jumps, and the radio's GPS (asked in the background, in a slot we do not transmit in).
    fn keep_time(&mut self) {
        if !self.air.live() {
            return;
        }
        let raw = clock::raw_ns();
        if let Some(j) = self.discipline.follow_wall(clock::wall_ns(), raw) {
            self.trim.clear();
            self.frame = None;
            eprintln!(
                "clock: the machine's clock was set, {:+.3} s: followed",
                j as f64 / 1e9
            );
        }
        match self.air.gps_take() {
            Some(Some(g)) => self.gps_synced(&g),
            Some(None) => self.gps_next = raw + GPS_RETRY_NS,
            None => {}
        }
    }

    /// The slot after `prev`: the next on the grid, unless the clock or a stall has moved past it. A live source that fell behind (a link that was down, a clock that was set)
    /// goes to the slot the clock is in, or to the next one when more than a second of it is gone: slots that are over are not worked off one by one.
    pub fn next_slot(&self, prev: i64) -> i64 {
        let p = self.proto.timing().period_ms;
        let next = prev + p;
        if !self.air.live() {
            return next;
        }
        let now = self.clock.now_ns().div_euclid(1_000_000);
        let cur = now - now.rem_euclid(p);
        if next.rem_euclid(p) != 0 || next < cur || next > cur + p {
            // (off the grid: the protocol was changed)
            if now - cur < 1_000 { cur } else { cur + p }
        } else {
            next
        }
    }

    /// `n` slots from `first_slot` (UTC milliseconds of a boundary), or until the stop flag when `n` is `None`.
    pub fn run(&mut self, first_slot: i64, n: Option<usize>) {
        let mut s = first_slot;
        let mut done = 0;
        while !self.stop.load(Ordering::Relaxed) && n.is_none_or(|n| done < n) {
            self.step_slot(s);
            s = self.next_slot(s);
            done += 1;
        }
    }
}

/// A clock change that makes the DTs heard so far stale.
const DEAD_NS: i64 = 30_000_000;

/// Drop the older half when a history is full.
fn cap<T>(v: &mut Vec<T>) {
    if v.len() >= HISTORY {
        v.drain(..HISTORY / 2);
    }
}
