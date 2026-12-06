//! The caller's side of a QSO: this station answers one station's CQ and works it through to the log. The other half of
//! [`crate::activator`] (which calls CQ and answers whoever calls); the same shape — pure, `heapless`, one [`Hunter::decide`] per own
//! transmit period with the messages addressed to this station decoded since the last call — so `hosttest/mfsk-app-shared` runs
//! every scenario below on the host.
//!
//! ## How it follows WSJT-X, and where it does not
//!
//! The reply is a function of the partner's latest message and of what this station last sent, as WSJT-X v3.2.0-rc1
//! `widgets/DecodedMessageReaction.cpp` `planProcessMessage` sets the next Tx message (Tx1 `THEM ME GRID`, Tx2 `-NN`, Tx3 `R-NN`,
//! Tx4 `RR73`, Tx5 `73`):
//!
//! | they send | this station sends | WSJT-X |
//! |---|---|---|
//! | a grid | Tx2, the report | 488-509 (`setTxMessageAndProgress(.., 2, Report)`) |
//! | `-NN` | Tx3, `R` and the report | 585-596 (`.., 3, RogerReport`) |
//! | `R-NN` | Tx4, `RR73`, logged when sent | 570-583 (`SetTxMessageIndex 4`, `Rogers`) |
//! | `RRR` / `RR73` | Tx5, `73`, logged when sent | 537-569 (`rogerAck` → `selectMessage(5)`) |
//! | `73` after our `RR73` | nothing more | 541 / 555-565 (`Rogers`: log, `selectMessage(6)`) |
//!
//! Logged when the first `RR73` or `73` goes out, as [`crate::activator`] (WSJT-X logs on the first 73 / RR73 sent); a repeat of the
//! partner's message gets the same reply again and no second log.
//!
//! **Deliberate divergences**, as the activator's:
//! - A partner who goes quiet is given up after [`Config::give_up_periods`] transmissions of the same message (the first call after
//!   [`Hunter::call_periods`]); WSJT-X keeps sending until its Tx watchdog (6 min by default).
//! - After a sign-off (`RR73` or `73` sent) silence ends the contact; WSJT-X stops after Tx5 by its "disable Tx after 73" setting.
//! - `73` from the partner after our `R-NN` is taken as their sign-off (we send 73 and log): WSJT-X reacts to a bare `73` only at
//!   `Rogers` (541) and otherwise keeps sending Tx3, but a partner who sends 73 has our roger report, which is what completes the QSO.

use heapless::String;

use crate::activator::{
    Call, Config, Exchange, Heard, PartnerStage, QsoRecord, TxMsg, best_from, report, std_msg,
    upper,
};

/// Where this station's side of the exchange stands: what it last sent.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Progress {
    /// Sent `THEM ME GRID` (WSJT-X `Replying`, Tx1).
    Replying,
    /// Sent the report (`Report`, Tx2).
    Report,
    /// Sent `R` and the report (`RogerReport`, Tx3).
    RogerReport,
    /// Sent `RR73` (`Rogers`, Tx4).
    Rogers,
    /// Sent `73` (`Signoff`, Tx5).
    Signoff,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HuntPhase {
    /// No target.
    Idle,
    /// Calling the target; nothing from them yet.
    Calling,
    /// The target has answered.
    Working,
}

/// What one decision produced.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HuntDecision {
    pub tx: Option<TxMsg>,
    pub logged: Option<QsoRecord>,
    pub phase: HuntPhase,
}

#[derive(Debug, Clone)]
struct Target {
    call: Call,
    grid: String<6>,
    /// SNR of their latest decode: the report, until one is sent.
    snr: i8,
    /// The report sent, frozen at the first one (a repeat sends the same).
    rst_sent: Option<i8>,
    rst_rcvd: Option<i8>,
    progress: Progress,
    last_tx: TxMsg,
    /// Transmissions of `last_tx` since the partner last said something new.
    sent: u8,
    first_period: Option<u32>,
    logged: bool,
}

/// Transmissions of the first call before giving up on a station that never answers.
pub const CALL_PERIODS: u8 = 4;

pub struct Hunter {
    cfg: Config,
    /// How many times the first call goes out before giving up. Default [`CALL_PERIODS`].
    pub call_periods: u8,
    phase: HuntPhase,
    target: Option<Target>,
}

impl Hunter {
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            call_periods: CALL_PERIODS,
            phase: HuntPhase::Idle,
            target: None,
        }
    }

    pub fn config(&self) -> &Config {
        &self.cfg
    }

    pub fn phase(&self) -> HuntPhase {
        self.phase
    }

    /// The station being called or worked.
    pub fn target(&self) -> Option<&str> {
        self.target.as_ref().map(|t| t.call.as_str())
    }

    /// The partner and what they are expected to send next (the decoder's AP aims at it), as
    /// [`crate::activator::Activator::partner_expectation`].
    pub fn partner_expectation(&self) -> Option<(&str, PartnerStage)> {
        let t = self.target.as_ref()?;
        Some((t.call.as_str(), PartnerStage::after(&t.last_tx)))
    }

    /// Call `target` (heard with `grid`, empty if none, at `snr`): `THEM ME GRID` from the next decision on. Replaces any contact
    /// under way. `false` if the call does not fit a message.
    pub fn call(&mut self, target: &str, grid: &str, snr: i8) -> bool {
        let call: Call = upper(target);
        let Some(last_tx) = std_msg(&call, &self.cfg.my_grid) else {
            return false;
        };
        self.target = Some(Target {
            call,
            grid: upper(grid),
            snr,
            rst_sent: None,
            rst_rcvd: None,
            progress: Progress::Replying,
            last_tx,
            sent: 0,
            first_period: None,
            logged: false,
        });
        self.phase = HuntPhase::Calling;
        true
    }

    pub fn stop(&mut self) {
        self.target = None;
        self.phase = HuntPhase::Idle;
    }

    /// Decide what to send in own period `period`, given every message addressed to this station decoded since the last call.
    pub fn decide(&mut self, period: u32, heard: &[Heard]) -> HuntDecision {
        let mut logged = None;
        let tx = self.decide_inner(period, heard, &mut logged);
        if let (Some(_), Some(t)) = (&tx, self.target.as_mut()) {
            t.first_period.get_or_insert(period);
        }
        HuntDecision {
            tx,
            logged,
            phase: self.phase,
        }
    }

    fn decide_inner(
        &mut self,
        period: u32,
        heard: &[Heard],
        logged: &mut Option<QsoRecord>,
    ) -> Option<TxMsg> {
        let cfg_give_up = self.cfg.give_up_periods;
        let call_periods = self.call_periods;
        let t = self.target.as_mut()?;
        let reply = best_from(heard, &t.call).and_then(|h| Self::reply(t, h));
        if let Some((tx, progress)) = reply {
            t.progress = progress;
            t.last_tx = tx;
            t.sent = 1;
            self.phase = HuntPhase::Working;
            if matches!(progress, Progress::Rogers | Progress::Signoff) && !t.logged {
                t.logged = true;
                *logged = Some(QsoRecord {
                    call: t.call.clone(),
                    grid: t.grid.clone(),
                    rst_sent: t.rst_sent.unwrap_or(t.snr),
                    rst_rcvd: t.rst_rcvd,
                    on_period: t.first_period.unwrap_or(period),
                    off_period: period,
                });
            }
            return Some(t.last_tx.clone());
        }
        if best_from(heard, &t.call).is_some_and(|h| h.exchange == Exchange::S73)
            && t.progress >= Progress::Rogers
        {
            // Their 73 after our sign-off: the contact is over (541, 555-565).
            self.stop();
            return None;
        }
        let limit = if self.phase == HuntPhase::Calling {
            call_periods
        } else {
            cfg_give_up
        };
        if t.progress >= Progress::Rogers || t.sent >= limit {
            // Signed off and nothing more from them, or gone quiet: give up (the divergence above).
            self.stop();
            return None;
        }
        t.sent += 1;
        Some(t.last_tx.clone())
    }

    /// The reply to the partner's message `h` and the progress it puts us at; `None` for a message with no reply (a bare call, a
    /// `73` before our roger).
    fn reply(t: &mut Target, h: &Heard) -> Option<(TxMsg, Progress)> {
        t.snr = h.snr;
        let msg = |t: &Target, ex: &str| std_msg(&t.call, ex);
        match &h.exchange {
            Exchange::Grid(g) => {
                t.grid = g.clone();
                let r = *t.rst_sent.get_or_insert(t.snr);
                Some((msg(t, &report(r, false))?, Progress::Report))
            }
            Exchange::Report(n) => {
                t.rst_rcvd = Some(*n);
                let r = *t.rst_sent.get_or_insert(t.snr);
                Some((msg(t, &report(r, true))?, Progress::RogerReport))
            }
            Exchange::RReport(n) => {
                t.rst_rcvd = Some(*n);
                Some((msg(t, "RR73")?, Progress::Rogers))
            }
            Exchange::Rrr | Exchange::Rr73 => Some((msg(t, "73")?, Progress::Signoff)),
            Exchange::S73 if t.progress == Progress::RogerReport => {
                Some((msg(t, "73")?, Progress::Signoff))
            }
            Exchange::S73 | Exchange::None => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ME: &str = "JL1NIE";

    fn hunter() -> Hunter {
        Hunter::new(Config::new(ME, "PM95"))
    }

    fn h(from: &str, ex: &str, snr: i8) -> Heard {
        Heard::parse(ME, ME, from, ex, snr).expect("addressed to us")
    }

    fn txt(hu: &Hunter, d: &HuntDecision) -> std::string::String {
        d.tx.as_ref()
            .map(|t| t.text(hu.config()).as_str().to_owned())
            .unwrap_or_default()
    }

    #[test]
    fn a_whole_contact_ending_in_rr73_is_logged_once_when_the_73_goes_out() {
        let mut hu = hunter();
        assert!(hu.call("JA1ABC", "PM96", -7));
        let d = hu.decide(0, &[]);
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE PM95");
        assert_eq!(d.phase, HuntPhase::Calling);
        let d = hu.decide(1, &[h("JA1ABC", "-12", -9)]);
        assert_eq!(
            txt(&hu, &d),
            "JA1ABC JL1NIE R-09",
            "Tx3 with our report of their latest decode"
        );
        assert_eq!(d.phase, HuntPhase::Working);
        assert!(d.logged.is_none());
        let d = hu.decide(2, &[h("JA1ABC", "RR73", -8)]);
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE 73");
        let log = d.logged.expect("logged at the 73");
        assert_eq!(
            (
                log.call.as_str(),
                log.grid.as_str(),
                log.rst_sent,
                log.rst_rcvd,
                log.on_period,
                log.off_period
            ),
            ("JA1ABC", "PM96", -9, Some(-12), 0, 2)
        );
        // they did not copy our 73 and repeat RR73: 73 again, no second log
        let d = hu.decide(3, &[h("JA1ABC", "RR73", -8)]);
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE 73");
        assert!(d.logged.is_none());
        // then silence: over
        let d = hu.decide(4, &[]);
        assert!(d.tx.is_none());
        assert_eq!(d.phase, HuntPhase::Idle);
    }

    #[test]
    fn rrr_is_answered_with_73_and_logged() {
        let mut hu = hunter();
        hu.call("JA1ABC", "", -7);
        hu.decide(0, &[]);
        hu.decide(1, &[h("JA1ABC", "+03", -5)]);
        let d = hu.decide(2, &[h("JA1ABC", "RRR", -5)]);
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE 73");
        assert_eq!(
            d.logged.map(|l| (l.rst_sent, l.rst_rcvd)),
            Some((-5, Some(3)))
        );
    }

    #[test]
    fn a_repeated_report_gets_the_same_roger_report() {
        let mut hu = hunter();
        hu.call("JA1ABC", "PM96", -7);
        hu.decide(0, &[]);
        let a = hu.decide(1, &[h("JA1ABC", "-12", -9)]);
        // they did not copy our R-09 and send the report again, now heard at -4: the report sent stays -09
        let b = hu.decide(2, &[h("JA1ABC", "-12", -4)]);
        assert_eq!(txt(&hu, &a), txt(&hu, &b));
        assert!(b.logged.is_none());
    }

    #[test]
    fn a_partner_who_answers_with_a_grid_gets_a_report_then_rr73_is_logged() {
        let mut hu = hunter();
        hu.call("JA1ABC", "", -7);
        hu.decide(0, &[]);
        let d = hu.decide(1, &[h("JA1ABC", "PM96", -11)]);
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE -11", "Tx2");
        let d = hu.decide(2, &[h("JA1ABC", "R-15", -10)]);
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE RR73", "Tx4");
        let log = d.logged.expect("logged at the RR73");
        assert_eq!(
            (log.grid.as_str(), log.rst_sent, log.rst_rcvd),
            ("PM96", -11, Some(-15))
        );
        // their 73: over, nothing sent, no second log
        let d = hu.decide(3, &[h("JA1ABC", "73", -10)]);
        assert!(d.tx.is_none() && d.logged.is_none());
        assert_eq!(hu.phase(), HuntPhase::Idle);
    }

    #[test]
    fn a_station_that_never_answers_is_called_call_periods_times() {
        let mut hu = hunter();
        hu.call("JA1ABC", "PM96", -7);
        // they work others (not addressed to us, so nothing reaches decide)
        let sent = (0..10)
            .take_while(|&p| hu.decide(p, &[]).tx.is_some())
            .count();
        assert_eq!(sent, CALL_PERIODS as usize);
        assert_eq!(hu.phase(), HuntPhase::Idle);
    }

    #[test]
    fn a_partner_who_goes_quiet_mid_contact_is_given_up_unlogged() {
        let mut hu = hunter();
        hu.call("JA1ABC", "PM96", -7);
        hu.decide(0, &[]);
        assert!(hu.decide(1, &[h("JA1ABC", "-12", -9)]).tx.is_some());
        let mut n = 1;
        let mut p = 2;
        loop {
            let d = hu.decide(p, &[]);
            assert!(d.logged.is_none());
            if d.tx.is_none() {
                break;
            }
            n += 1;
            p += 1;
        }
        assert_eq!(n, Config::new(ME, "PM95").give_up_periods as usize);
        assert_eq!(hu.phase(), HuntPhase::Idle);
    }

    #[test]
    fn a_73_before_our_roger_is_not_a_contact() {
        let mut hu = hunter();
        hu.call("JA1ABC", "PM96", -7);
        hu.decide(0, &[]);
        let d = hu.decide(1, &[h("JA1ABC", "73", -9)]);
        assert!(d.logged.is_none());
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE PM95", "keeps calling");
    }

    #[test]
    fn a_73_after_our_roger_report_ends_and_logs_the_contact() {
        let mut hu = hunter();
        hu.call("JA1ABC", "PM96", -7);
        hu.decide(0, &[]);
        hu.decide(1, &[h("JA1ABC", "-12", -9)]);
        let d = hu.decide(2, &[h("JA1ABC", "73", -9)]);
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE 73");
        assert!(d.logged.is_some());
    }

    #[test]
    fn others_messages_to_us_do_not_move_the_contact() {
        let mut hu = hunter();
        hu.call("JA1ABC", "PM96", -7);
        hu.decide(0, &[]);
        let d = hu.decide(1, &[h("JA2XYZ", "-01", 0)]);
        assert_eq!(txt(&hu, &d), "JA1ABC JL1NIE PM95");
        assert_eq!(d.phase, HuntPhase::Calling);
    }

    #[test]
    fn the_expected_message_follows_what_we_sent() {
        let mut hu = hunter();
        hu.call("JA1ABC", "PM96", -7);
        hu.decide(0, &[]);
        assert_eq!(
            hu.partner_expectation(),
            Some(("JA1ABC", PartnerStage::Replying))
        );
        hu.decide(1, &[h("JA1ABC", "-12", -9)]);
        assert_eq!(
            hu.partner_expectation(),
            Some(("JA1ABC", PartnerStage::Rogers))
        );
        hu.decide(2, &[h("JA1ABC", "RR73", -9)]);
        assert_eq!(
            hu.partner_expectation(),
            Some(("JA1ABC", PartnerStage::Signoff))
        );
    }

    #[test]
    fn portable_calls_work_both_ways() {
        let mut hu = Hunter::new(Config::new("JL1NIE/P", "PM95"));
        hu.call("ja1abc/p", "", -7);
        let d = hu.decide(0, &[]);
        assert_eq!(txt(&hu, &d), "JA1ABC/P JL1NIE/P PM95");
        let r = Heard::parse("JL1NIE/P", "JL1NIE", "JA1ABC/P", "-03", -2)
            .expect("base call reaches us");
        let d = hu.decide(1, &[r]);
        assert_eq!(txt(&hu, &d), "JA1ABC/P JL1NIE/P R-02");
    }
}
