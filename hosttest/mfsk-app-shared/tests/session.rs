//! `session`: the QSO machines of one station as one value (`embedded-poc/mfsk-app-shared/src/session.rs`, moved out of `rp2350-wifi/src/qso.rs`).
//!
//! The reference for "as the Pico did" is `qso.rs` at `c4764082` **read, not run** (it is firmware, it has never run a QSO on a board: `web.rs`'s own note). The
//! scenarios below are the ones its header and `activator.rs` / `hunter.rs` give. Nothing here reads a clock: every time is an argument.
use mfsk_app_shared_hosttest::session::*;
use mfsk_app_shared_hosttest::web_ui::{COMMANDS, QsoPhase, QsoRole};

const ME: &str = "JL1NIE/P";
const BUFFER_NS: i64 = 150_000_000;
const RATE: u32 = 8_000;
/// UTC seconds, slot-aligned (parity 0): 15000 / 15 = 1000, even.
const T0: i64 = 15_000;

/// The tests keep their times in seconds; the session names a slot by its start in ms.
fn ms(s: i64) -> i64 {
    s * 1000
}

fn packs(_: &str, _: &str) -> bool {
    true
}

fn ready() -> Session {
    let mut s = Session::new();
    assert!(
        s.command("me JL1NIE/P PM95", ms(T0 + 3), packs)
            .unwrap()
            .is_ok()
    );
    // armed: a contact counts toward the activation only when its closing message goes out (the dry cases disarm)
    assert!(s.command("arm 40", ms(T0 + 3), packs).unwrap().is_ok());
    s
}

fn cmd(s: &mut Session, line: &str) -> Result<Effect, &'static str> {
    s.command(line, ms(T0 + 3), packs)
        .expect("a session command")
}

/// The decision after slot `slot_s`, taken just before the next boundary (on time).
fn decide(s: &mut Session, slot_s: i64) -> Slot {
    s.slot_done(
        ms(slot_s),
        (slot_s + 15) * 1_000_000_000 - 500_000_000,
        BUFFER_NS,
        RATE,
    )
}

fn decided(slot: Slot) -> Outcome {
    match slot {
        Slot::Decided(o) => o,
        other => panic!("expected a decision, got {other:?}"),
    }
}

fn text(o: &Outcome) -> String {
    let (m, cfg) = o.tx.as_ref().expect("a message");
    m.text(cfg).to_string()
}

/// Our CQ is out, then `call` answers in the other parity: report, R-report, RR73. Returns the slot the next decision starts after.
fn cq_contact(s: &mut Session, ps: i64, call: &str) -> (Outcome, i64) {
    s.decoded(
        ms(ps),
        &format!("{ME} {call} FN31"),
        -8.0,
        1_000.0,
        0.1,
        true,
    );
    let a = decided(decide(s, ps));
    assert_eq!(text(&a), format!("{call} {ME} -08"), "the report");
    let ps = ps + 30;
    s.decoded(
        ms(ps),
        &format!("{ME} {call} R-12"),
        -8.0,
        1_000.0,
        0.1,
        true,
    );
    let b = decided(decide(s, ps));
    assert_eq!(text(&b), format!("{call} {ME} RR73"));
    (b, ps + 30)
}

#[test]
fn a_cq_is_answered_through_to_the_log() {
    let mut s = ready();
    cmd(&mut s, "cq").unwrap();
    assert_eq!(s.snapshot().role, QsoRole::Cq);
    // the first decision, after slot T0 (parity 0): our slots are the other parity, 15015
    let o = decided(decide(&mut s, T0));
    assert_eq!(o.tx_slot, ms(T0 + 15));
    assert_eq!(text(&o), "CQ JL1NIE/P PM95");
    assert_eq!(o.phase, QsoPhase::Cq);
    assert!(o.logged.is_none());

    let (b, _) = cq_contact(&mut s, T0 + 30, "W1AW");
    let l = b.logged.expect("logged when RR73 goes out");
    assert_eq!(l.rec.call.as_str(), "W1AW");
    assert_eq!(l.rec.rst_sent, -8);
    assert_eq!(l.rec.rst_rcvd, Some(-12));
    assert_eq!(l.by, QsoRole::Cq);
    assert_eq!(s.activation().logged, 1);
    assert_eq!(s.snapshot().logged, 1);
}

/// `cq TOKEN` and `cq NNN` reach the air: the message is made with the CQ machine's settings (`qso.rs` made it from a fresh config and sent a plain CQ).
#[test]
fn the_cq_modifier_is_transmitted() {
    for (line, want) in [
        ("cq POTA", "CQ POTA JL1NIE/P PM95"),
        ("cq 007", "CQ 007 JL1NIE/P PM95"),
        ("cq", "CQ JL1NIE/P PM95"),
    ] {
        let mut s = ready();
        cmd(&mut s, line).unwrap();
        assert_eq!(text(&decided(decide(&mut s, T0))), want, "{line}");
        assert_eq!(s.snapshot().next_tx, want);
    }
}

/// A machine that is not armed still logs what it decides, and says the closing message was not sent (`Logged::sent`): `qso.rs` logged both alike.
#[test]
fn a_contact_logged_while_dry_says_it_was_not_sent() {
    for (arm, sent) in [(false, false), (true, true)] {
        let mut s = ready();
        if !arm {
            cmd(&mut s, "disarm").unwrap();
        }
        cmd(&mut s, "cq").unwrap();
        decided(decide(&mut s, T0));
        let (b, _) = cq_contact(&mut s, T0 + 30, "W1AW");
        let l = b.logged.expect("logged either way");
        assert_eq!(l.sent, sent, "armed: {arm}");
    }
}

/// `me` with a grid that is not ASCII is refused: the grid is cut by bytes, and `me K1ABC aÄÄ` (5 bytes, a character split at byte 4) panicked the slot thread.
#[test]
fn a_non_ascii_grid_is_refused_not_cut() {
    let mut s = Session::new();
    assert!(cmd(&mut s, "me K1ABC aÄÄ").is_err());
    assert!(cmd(&mut s, "me K1ABC ÄÄ").is_err());
    assert!(cmd(&mut s, "me K1ABC FN31").is_ok());
}

/// `target` and `reset` change the count the running CQ machine took when it was made, which they cannot reach: refused while a CQ runs, so the page never shows a number
/// the machine does not act on. After `stop` they work, and the next `cq` takes them.
#[test]
fn target_and_reset_are_refused_while_a_cq_runs() {
    let mut s = ready();
    cmd(&mut s, "cq").unwrap();
    assert_eq!(
        cmd(&mut s, "target 3").unwrap_err(),
        "target: stop the CQ first"
    );
    assert_eq!(
        cmd(&mut s, "reset").unwrap_err(),
        "reset: stop the CQ first"
    );
    cmd(&mut s, "stop").unwrap();
    cmd(&mut s, "target 3").unwrap();
    assert_eq!(s.activation().target, 3);
    cmd(&mut s, "reset").unwrap();
}

/// The activation counts the contacts whose closing message went out: a dry one (not armed) is logged, and does not move the count.
#[test]
fn a_dry_contact_does_not_count_toward_the_target() {
    for (arm, count) in [(false, 0), (true, 1)] {
        let mut s = ready();
        if !arm {
            cmd(&mut s, "disarm").unwrap();
        }
        cmd(&mut s, "cq").unwrap();
        decided(decide(&mut s, T0));
        let (b, _) = cq_contact(&mut s, T0 + 30, "W1AW");
        assert!(b.logged.is_some());
        assert_eq!(s.activation().logged, count, "armed: {arm}");
    }
}

/// `ref` sets the activation's award reference, upper-cased and bounded; `ref off` clears it; anything else is refused and leaves what was set.
#[test]
fn the_reference_is_set_checked_and_cleared() {
    let mut s = ready();
    assert_eq!(s.reference(), None);
    cmd(&mut s, "ref sota ja/tk-001").unwrap();
    assert_eq!(s.reference(), Some(("SOTA", "JA/TK-001")));
    cmd(&mut s, "ref POTA JA-0001").unwrap();
    assert_eq!(s.reference(), Some(("POTA", "JA-0001")));
    for bad in [
        "ref",
        "ref SOTA",
        "ref IOTA EU-005",
        "ref SOTA JA TK",
        "ref SOTA ABCDEFGHIJKLMNOPQ",
        "ref POTA JA_0001",
    ] {
        assert!(cmd(&mut s, bad).is_err(), "{bad}");
        assert_eq!(
            s.reference(),
            Some(("POTA", "JA-0001")),
            "{bad} must leave it"
        );
    }
    cmd(&mut s, "ref off").unwrap();
    assert_eq!(s.reference(), None);
}

#[test]
fn a_slot_is_decided_once() {
    let mut s = ready();
    cmd(&mut s, "cq").unwrap();
    decided(decide(&mut s, T0));
    assert!(
        matches!(decide(&mut s, T0), Slot::None),
        "the same slot twice"
    );
    // the next slot after that is the partner's (the other parity): no decision
    assert!(matches!(decide(&mut s, T0 + 15), Slot::None));
}

#[test]
fn no_machine_no_decision() {
    let mut s = ready();
    assert!(matches!(decide(&mut s, T0), Slot::None));
    // and a decode is remembered but pooled for nobody
    s.decoded(ms(T0), &format!("{ME} W1AW FN31"), -5.0, 1_000.0, 0.0, true);
    cmd(&mut s, "cq").unwrap();
    let o = decided(decide(&mut s, T0));
    assert_eq!(
        text(&o),
        "CQ JL1NIE/P PM95",
        "a message heard with no machine running is not replayed"
    );
}

/// Past the frame's start by more than the cut limit nothing is sent for that slot, and what was heard waits for the next one.
#[test]
fn a_late_decision_sends_nothing_and_keeps_what_was_heard() {
    let mut s = ready();
    cmd(&mut s, "cq").unwrap();
    decided(decide(&mut s, T0));
    let ps = T0 + 30;
    s.decoded(ms(ps), &format!("{ME} W1AW FN31"), -8.0, 1_000.0, 0.1, true);
    let t = ps + 15;
    let late = mfsk_app_shared_hosttest::tx_plan::send_start_ns(t, BUFFER_NS)
        + mfsk_app_shared_hosttest::tx_plan::MAX_CUT_NS
        + 1;
    match s.slot_done(ms(ps), late, BUFFER_NS, RATE) {
        Slot::TooLate(x) => assert_eq!(x, ms(t)),
        other => panic!("{other:?}"),
    }
    // not decided: the same slot can still be decided on time, with the caller still in the pool
    let o = decided(decide(&mut s, ps));
    assert_eq!(text(&o), format!("W1AW {ME} -08"));
}

#[test]
fn dry_until_armed_then_one_less_each_transmission() {
    let mut s = ready();
    cmd(&mut s, "disarm").unwrap();
    cmd(&mut s, "cq").unwrap();
    let o = decided(decide(&mut s, T0));
    assert!(
        o.tx.is_some() && o.armed_left.is_none(),
        "unarmed: decided, not to be keyed"
    );
    cmd(&mut s, "arm 2").unwrap();
    assert_eq!(s.snapshot().armed_left, 2);
    let o = decided(decide(&mut s, T0 + 30));
    assert_eq!(o.armed_left, Some(1));
    let o = decided(decide(&mut s, T0 + 60));
    assert_eq!(o.armed_left, Some(0));
    let o = decided(decide(&mut s, T0 + 90));
    assert!(o.armed_left.is_none(), "used up: dry again");
    assert_eq!(cmd(&mut s, "disarm"), Ok(Effect::Abort));
    assert_eq!(s.armed(), 0);
}

#[test]
fn stop_ends_the_machine_and_asks_for_the_stop_effect() {
    let mut s = ready();
    cmd(&mut s, "cq").unwrap();
    decided(decide(&mut s, T0));
    assert_eq!(cmd(&mut s, "stop"), Ok(Effect::Stop));
    assert_eq!(s.snapshot().role, QsoRole::Off);
    assert_eq!(s.snapshot().phase, QsoPhase::Idle);
    assert_eq!(s.snapshot().next_tx, "");
    assert!(matches!(decide(&mut s, T0 + 30), Slot::None));
}

/// Halt in the middle of a contact: after `stop` the partner's next message gets no reply.
#[test]
fn halt_mid_contact_sends_nothing_more() {
    let mut s = ready();
    cmd(&mut s, "cq").unwrap();
    cmd(&mut s, "arm").unwrap();
    decided(decide(&mut s, T0));
    let ps = T0 + 30;
    s.decoded(ms(ps), &format!("{ME} W1AW FN31"), -8.0, 1_000.0, 0.1, true);
    let o = decided(decide(&mut s, ps));
    assert_eq!(o.armed_left, Some(8));
    cmd(&mut s, "stop").unwrap();
    s.decoded(
        ms(ps + 30),
        &format!("{ME} W1AW R-12"),
        -8.0,
        1_000.0,
        0.1,
        true,
    );
    assert!(matches!(decide(&mut s, ps + 30), Slot::None));
}

#[test]
fn the_commands_refuse_what_they_cannot_do() {
    let mut s = Session::new();
    assert!(cmd(&mut s, "cq").is_err(), "no me yet");
    assert!(cmd(&mut s, "call W1AW").is_err());
    assert!(cmd(&mut s, "me JL1NIE").is_err(), "no grid");
    assert!(
        s.command("me JL1NIE PM95", ms(T0), |_, _| false)
            .unwrap()
            .is_err(),
        "does not pack"
    );
    assert!(cmd(&mut s, "me JL1NIE PM95").is_ok());
    assert!(cmd(&mut s, "call W1AW").is_err(), "not heard");
    assert!(cmd(&mut s, "txdf 100").is_err());
    assert!(cmd(&mut s, "txdf 1800").is_ok());
    assert_eq!(s.txdf(), 1_800.0);
    assert!(cmd(&mut s, "arm x").is_err());
    assert!(cmd(&mut s, "cq !x").is_err());
    assert!(
        cmd(&mut s, "cq 12").is_err(),
        "two digits are not a CQ number"
    );
    assert!(
        s.command("dial 7074000", ms(T0), packs).is_none(),
        "a settings line is not the session's"
    );
}

/// The caller's side: a station heard calling CQ is called, answers, and the contact is logged by the caller's machine.
fn hunt_contact(s: &mut Session, hs: i64, call: &str) -> Outcome {
    s.decoded(
        ms(hs),
        &format!("CQ {call} FN31"),
        -5.0,
        1_200.0,
        0.2,
        false,
    );
    cmd(s, &format!("call {call}")).unwrap();
    let a = decided(decide(s, hs));
    assert_eq!(a.tx_slot, ms(hs + 15));
    assert_eq!(text(&a), format!("{call} {ME} PM95"), "Tx1");
    s.decoded(
        ms(hs + 30),
        &format!("{ME} {call} -10"),
        -9.0,
        1_200.0,
        0.2,
        true,
    );
    let b = decided(decide(s, hs + 30));
    assert_eq!(text(&b), format!("{call} {ME} R-09"), "Tx3");
    s.decoded(
        ms(hs + 60),
        &format!("{ME} {call} RR73"),
        -9.0,
        1_200.0,
        0.2,
        true,
    );
    decided(decide(s, hs + 60))
}

#[test]
fn a_called_station_is_worked_to_the_log() {
    let mut s = ready();
    let o = hunt_contact(&mut s, T0, "K1ABC");
    assert_eq!(text(&o), format!("K1ABC {ME} 73"));
    let l = o.logged.expect("logged");
    assert_eq!(l.rec.call.as_str(), "K1ABC");
    assert_eq!(l.by, QsoRole::Call);
    assert_eq!(s.activation().logged, 1);
}

/// One transmitter owner: calling while CQ is out replaces the CQ machine, and from then on every decision is the caller's.
#[test]
fn calling_replaces_cq_and_no_decision_carries_both() {
    let mut s = ready();
    cmd(&mut s, "cq").unwrap();
    decided(decide(&mut s, T0));
    s.decoded(ms(T0 + 30), "CQ K1ABC FN31", -5.0, 1_200.0, 0.2, false);
    cmd(&mut s, "call K1ABC").unwrap();
    assert_eq!(s.snapshot().role, QsoRole::Call);
    assert_eq!(s.snapshot().phase, QsoPhase::Calling);
    // a caller to our CQ now is not answered by a CQ machine (there is none)
    s.decoded(
        ms(T0 + 30),
        &format!("{ME} W1AW FN31"),
        -8.0,
        1_000.0,
        0.1,
        true,
    );
    let o = decided(decide(&mut s, T0 + 30));
    let t = text(&o);
    assert!(t.starts_with("K1ABC "), "{t}: only the caller's message");
    assert!(!t.starts_with("CQ") && !t.contains("W1AW"));
}

/// The count of contacts is the activation's: CQ (2) then a call (1) then CQ again counts three, and the CQ stops at the target counting all of them.
#[test]
fn the_count_survives_a_switch_and_the_target_counts_all_of_it() {
    let mut s = ready();
    cmd(&mut s, "target 4").unwrap();
    cmd(&mut s, "cq").unwrap();
    decided(decide(&mut s, T0));
    let (_, ps) = cq_contact(&mut s, T0 + 30, "W1AW");
    let (_, ps) = cq_contact(&mut s, ps, "N2XYZ");
    assert_eq!(s.activation().logged, 2);

    // calling someone: the caller's machine logs the third
    let o = hunt_contact(&mut s, ps + 30, "K1ABC");
    assert!(o.logged.is_some());
    assert_eq!(s.activation().logged, 3);
    assert_eq!(s.snapshot().logged, 3);

    // back to CQ: one left of four, not four. The clock puts our slots in parity 1, so the next slot to decide after is parity 0
    let ps = ps + 30 + 60 + 30;
    assert_eq!(ps.rem_euclid(30), 0);
    cmd(&mut s, "cq").unwrap();
    assert_eq!(s.snapshot().role, QsoRole::Cq);
    assert_eq!(
        s.snapshot().logged,
        3,
        "the count was not reset by the switch"
    );
    decided(decide(&mut s, ps));
    let (b, _) = cq_contact(&mut s, ps + 30, "W9ZZZ");
    assert!(b.logged.is_some());
    assert_eq!(s.activation().logged, 4);
    assert_eq!(
        b.phase,
        QsoPhase::Done,
        "the CQ machine stops at 4 counting the three before the switch (it was given 1, not 4)"
    );
}

#[test]
fn a_reached_target_refuses_a_new_cq_until_reset() {
    let mut s = ready();
    cmd(&mut s, "target 1").unwrap();
    cmd(&mut s, "cq").unwrap();
    decided(decide(&mut s, T0));
    let (b, _) = cq_contact(&mut s, T0 + 30, "W1AW");
    assert!(b.logged.is_some());
    assert_eq!(
        s.snapshot().phase,
        QsoPhase::Done,
        "the CQ machine reached its (remaining) target"
    );
    cmd(&mut s, "stop").unwrap();
    assert!(cmd(&mut s, "cq").unwrap_err().contains("target"));
    cmd(&mut s, "reset").unwrap();
    assert!(cmd(&mut s, "cq").is_ok());
    assert_eq!(s.snapshot().logged, 0);
}

#[test]
fn the_snapshot_names_the_partner_and_the_next_message() {
    let mut s = ready();
    cmd(&mut s, "cq").unwrap();
    decided(decide(&mut s, T0));
    assert_eq!(s.snapshot().next_tx, "CQ JL1NIE/P PM95");
    s.decoded(
        ms(T0 + 30),
        &format!("{ME} W1AW FN31"),
        -8.0,
        1_000.0,
        0.1,
        true,
    );
    let o = decided(decide(&mut s, T0 + 30));
    let snap = s.snapshot();
    assert_eq!(snap.partner, "W1AW");
    assert_eq!(snap.phase, QsoPhase::Working);
    assert_eq!(snap.next_tx, text(&o));
    assert!(
        o.ctx.is_some(),
        "the decoder's QSO context for the partner's reply"
    );
}

#[test]
fn stations_heard_are_remembered_and_the_oldest_goes() {
    let mut s = ready();
    for i in 0..(STATIONS as i64 + 3) {
        s.decoded(
            ms(T0 + i * 15),
            &format!("CQ K{i}AB FN31"),
            -5.0,
            1_000.0,
            0.0,
            false,
        );
    }
    assert_eq!(s.stations_heard(), STATIONS);
    assert!(cmd(&mut s, "call K0AB").is_err(), "the oldest went");
    assert!(cmd(&mut s, &format!("call K{}AB", STATIONS + 2)).is_ok());
}

#[test]
fn to_me_matches_the_base_call_and_hashed_calls() {
    let mut s = ready();
    assert!(!s.to_me("JL1NIE/P W1AW FN31"), "no machine");
    cmd(&mut s, "cq").unwrap();
    assert!(s.to_me("JL1NIE/P W1AW FN31"));
    assert!(s.to_me("<JL1NIE/P> W1AW R-10"));
    assert!(s.to_me("JL1NIE W1AW R-10"), "a caller who drops our /P");
    assert!(!s.to_me("K1ABC W1AW FN31"));
}

// ---- the command table covers every word the parsers accept ----

/// The words of the arms of the `match cmd {` that follows `from` in a source file's text: the lines at the arm indentation (that of the first line after the
/// `match`) that open with a string literal followed by `=>`, `|` or `if`. Inner matches are deeper and are not read.
fn arm_words(src: &str, from: &str) -> Vec<String> {
    let start = src.find(from).unwrap_or_else(|| panic!("{from} not found"));
    let m = start
        + src[start..]
            .find("match cmd {")
            .unwrap_or_else(|| panic!("no `match cmd` after {from}"));
    let mut lines = src[m..].lines().skip(1);
    let first = lines.next().unwrap();
    let indent = first.len() - first.trim_start().len();
    let mut out = Vec::new();
    for line in std::iter::once(first).chain(lines) {
        let ind = line.len() - line.trim_start().len();
        if !line.trim().is_empty() && ind < indent {
            break; // the match's closing brace
        }
        if ind != indent || !line.trim_start().starts_with('"') {
            continue;
        }
        let mut r = line.trim_start();
        // `"show" | "" =>` : every alternative before the arrow
        loop {
            let w = r.strip_prefix('"').unwrap();
            let e = w.find('"').unwrap();
            out.push(w[..e].to_string());
            r = w[e + 1..].trim_start();
            match r.strip_prefix('|') {
                Some(next) if next.trim_start().starts_with('"') => r = next.trim_start(),
                _ => break,
            }
        }
    }
    out.retain(|w| !w.is_empty());
    out
}

const SESSION_RS: &str = include_str!("../../../embedded-poc/mfsk-app-shared/src/session.rs");
const CONFIG_RS: &str = include_str!("../../../embedded-poc/rp2350-wifi/src/config.rs");

/// Every word `Session::command` and `config::apply` accept is in `COMMANDS` (a word missing there would be classified as "needs the account, not keying": a new keying
/// command would be let through the web on the account alone), and every word in the table is accepted by one of them.
#[test]
fn every_word_the_parsers_accept_is_in_the_command_table() {
    let session = arm_words(SESSION_RS, "pub fn command(");
    let config = arm_words(CONFIG_RS, "pub fn apply(");
    assert!(session.len() >= 11, "the arm reader found {session:?}");
    assert!(config.len() >= 11, "the arm reader found {config:?}");
    let table: Vec<&str> = COMMANDS.iter().map(|c| c.name).collect();
    for w in session.iter().chain(&config) {
        assert!(
            table.contains(&w.as_str()),
            "{w:?} is accepted but not in COMMANDS"
        );
    }
    for w in &table {
        assert!(
            session.iter().chain(&config).any(|a| a == w),
            "{w:?} is in COMMANDS but no parser accepts it"
        );
    }
}

/// And the session answers `Some` to exactly its own words.
#[test]
fn the_session_claims_its_words_and_no_others() {
    let words = arm_words(SESSION_RS, "pub fn command(");
    let mut s = ready();
    for w in &words {
        // `Some` whatever the result (a bad argument is an error, not "not mine")
        assert!(s.command(w, ms(T0), packs).is_some(), "{w}");
    }
    for w in arm_words(CONFIG_RS, "pub fn apply(") {
        assert!(
            s.command(&w, ms(T0), packs).is_none(),
            "{w} is the settings'"
        );
    }
}

/// The a-priori rung is reported to the operator: `Off` when there is a partner and no context, and the transition is said once per QSO.
#[test]
fn the_rung_off_is_reported_once_per_qso() {
    use mfsk_app_shared_hosttest::web_ui::ApRung;
    let mut s = Session::new();
    assert_eq!(s.snapshot().ap, ApRung::Idle);
    assert!(!s.set_ap(true, true), "built: on, nothing to say");
    assert_eq!(s.snapshot().ap, ApRung::On);
    assert!(s.set_ap(true, false), "a partner and no context: said");
    assert_eq!(s.snapshot().ap, ApRung::Off);
    assert!(!s.set_ap(true, false), "the same QSO: not again");
    assert!(!s.set_ap(false, false));
    assert_eq!(s.snapshot().ap, ApRung::Idle);
    assert!(s.set_ap(true, false), "the next QSO: said again");
}
