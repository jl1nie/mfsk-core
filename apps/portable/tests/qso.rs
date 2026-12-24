//! `mfsk-portable`, closed loop: our QSO machines against the other station's, through the library's encoder, noise and the cells flow's real decode.
//!
//! Virtual time, a seeded noise floor: nothing here reads a clock. These decode for real, so run them with `--release`
//! (`cargo test -p mfsk-portable --release`); in a debug build each slot takes many seconds.
use std::sync::OnceLock;
use std::sync::mpsc::sync_channel;

use mfsk_app_shared_hosttest::session::Logged;
use mfsk_app_shared_hosttest::web_ui::QsoRole;
use mfsk_portable::air::{Air, Far, Proto, SimAir};
use mfsk_portable::clock::VirtualClock;
use mfsk_portable::engine::{CmdReq, Engine, TxRecord};
use mfsk_portable::server::Hub;

/// 2026-12-08 12:00:00 UTC; a multiple of 30 s, so its slot is parity 0. The far station transmits in parity 0, we in parity 1.
const START: i64 = 1_796_731_200;

fn engine(far: Far, snr: f64) -> Engine {
    Engine::new(
        Box::new(VirtualClock::new(START * 1_000_000_000)),
        Box::new(SimAir::new(1, snr, far)),
    )
}

fn run(e: &mut Engine, from: i64, slots: usize) {
    for i in 0..slots as i64 {
        e.step_slot((from + 15 * i) * 1000);
    }
}

fn send(e: &mut Engine, line: &str) {
    e.command(line)
        .unwrap_or_else(|err| panic!("{line}: {err}"));
}

fn texts(e: &Engine) -> Vec<String> {
    e.tx_log.iter().map(|t| t.text.clone()).collect()
}

/// A CQ answered by a station that calls, runs to RR73 and 73: the one run both the closed-loop test and the stalled-client test judge.
fn cq_run() -> (Vec<TxRecord>, Vec<Logged>) {
    let mut e = engine(Far::hunter("W1AW", "FN31", 0, 1_000.0), -10.0);
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 12);
    (e.tx_log.clone(), e.logged.clone())
}

fn baseline() -> &'static (Vec<TxRecord>, Vec<Logged>) {
    static B: OnceLock<(Vec<TxRecord>, Vec<Logged>)> = OnceLock::new();
    B.get_or_init(cq_run)
}

#[test]
fn a_cq_is_answered_and_logged_at_minus_10_db() {
    let (tx, logged) = baseline();
    let t: Vec<&str> = tx.iter().map(|t| t.text.as_str()).collect();
    assert_eq!(t[0], "CQ JL1NIE/P PM95");
    assert!(t[1].starts_with("W1AW JL1NIE/P -"), "the report: {t:?}");
    assert_eq!(t[2], "W1AW JL1NIE/P RR73", "{t:?}");
    assert_eq!(logged.len(), 1, "one contact, logged once: {logged:?}");
    let l = &logged[0];
    assert!(l.sent, "armed: the RR73 went out");
    assert_eq!(l.rec.call.as_str(), "W1AW");
    assert_eq!(l.by, QsoRole::Cq);
    assert!(l.rec.rst_rcvd.is_some(), "their report reached us");
    // the whole exchange within six of our transmissions
    assert!(tx.len() >= 3 && tx.iter().position(|t| t.text.ends_with("RR73")).unwrap() < 6);
}

#[test]
fn a_called_station_is_worked_to_the_log() {
    let mut e = engine(Far::cq("W1AW", "FN31", 0, 1_000.0), -10.0);
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "arm 40");
    // the far station calls CQ in its slots; four slots are enough for it to be heard
    run(&mut e, START, 4);
    assert!(
        e.decodes.iter().any(|(_, t)| t.starts_with("CQ W1AW")),
        "the far CQ was not decoded: {:?}",
        e.decodes
    );
    send(&mut e, "call W1AW");
    run(&mut e, START + 15 * 4, 8);
    let t = texts(&e);
    assert!(t[0].starts_with("W1AW JL1NIE/P PM95"), "Tx1: {t:?}");
    assert_eq!(e.logged.len(), 1, "{t:?} {:?}", e.decodes);
    assert_eq!(e.logged[0].rec.call.as_str(), "W1AW");
    assert_eq!(e.logged[0].by, QsoRole::Call);
}

/// The precision guard (principle 5): a CQ with nobody answering, on a pure noise floor, decodes nothing, logs nothing and sends nothing but its CQ.
#[test]
fn noise_only_logs_nothing() {
    let mut e = engine(Far::silent(), -10.0);
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 20);
    assert!(e.decodes.is_empty(), "phantom decodes: {:?}", e.decodes);
    assert!(e.logged.is_empty());
    assert!(
        !e.tx_log.is_empty() && e.tx_log.iter().all(|t| t.text == "CQ JL1NIE/P PM95"),
        "{:?}",
        texts(&e)
    );
}

/// Halt in the middle of a contact: after `disarm`, no frame is keyed for any later slot.
#[test]
fn halt_mid_contact_keys_nothing_more() {
    let mut e = engine(Far::hunter("W1AW", "FN31", 0, 1_000.0), -10.0);
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    // our CQ in slot 1 (START+15), the far call in START+30, our report goes out in START+45
    run(&mut e, START, 4);
    assert!(
        e.tx_log.len() >= 2 && e.tx_log[1].text.starts_with("W1AW JL1NIE/P -"),
        "{:?}",
        texts(&e)
    );
    let sent = e.tx_log.len();
    send(&mut e, "disarm");
    run(&mut e, START + 15 * 4, 8);
    assert_eq!(
        e.tx_log.len(),
        sent,
        "something was keyed after disarm: {:?}",
        texts(&e)
    );
    // The far station had already answered our report (R-report) before the halt, so the unarmed machine goes on to decide RR73 and logs the contact: the closing message was
    // never sent. That is `qso.rs`'s dry-run behaviour, kept; `sent` is how a log writer tells these apart (`ZERO2W_WEB_UI.md`, scenario table).
    assert!(
        !e.logged.is_empty(),
        "the unarmed machine finishes the contact it was in (else this test says nothing)"
    );
    assert!(
        e.logged.iter().all(|l| !l.sent),
        "a contact logged after the halt claims its RR73 went out: {:?}",
        e.logged.iter().map(|l| l.sent).collect::<Vec<_>>()
    );
}

/// The same guard with the AP context on: a partner is expected (`call W1AW`) and the far station never answers, so the decoder is aimed at
/// a call that is not there. Nothing may be decoded or logged out of the noise. A standard call and a `/P` one (whose locks carry the flag bit and i3 = 010); a `/1` is refused by
/// `me` (the QSO machines send type 1 and 2 messages only), so it has no run to guard.
#[test]
fn noise_after_a_call_logs_nothing() {
    for me in ["JL1NIE", "JL1NIE/P"] {
        noise_after_a_call_logs_nothing_as(me);
    }
}

fn noise_after_a_call_logs_nothing_as(me: &str) {
    let mut e = engine(Far::silent(), -10.0);
    send(&mut e, &format!("me {me} PM95"));
    // W1AW is "heard" by hand (the far station is silent), so the call is accepted and the decoder is aimed at it
    send(&mut e, "sim CQ W1AW FN31");
    send(&mut e, "call W1AW");
    send(&mut e, "arm 40");
    // the hunter gives up after its retries and the context goes with it: watch every slot, not the last
    let mut engaged = 0;
    for i in 0..20 {
        e.step_slot((START + 15 * i) * 1000);
        engaged += e.ap_active() as usize;
    }
    assert!(
        engaged >= 3,
        "{me}: the AP context was set after {engaged} slots: this run guarded little"
    );
    assert!(
        e.decodes.is_empty(),
        "{me}: phantom decodes: {:?}",
        e.decodes
    );
    assert!(e.logged.is_empty());
    assert!(
        e.tx_log
            .iter()
            .all(|t| t.text.starts_with(&format!("W1AW {me}"))),
        "{:?}",
        texts(&e)
    );
}

/// A portable station with `/P` gets the partner's context: `ApContext` locks the call's 28 bits, the flag bit after them and i3 = 010 (#792 step 1). **Fails if** a `/P`
/// MyCall goes back to no context (the rung silently off on a summit).
#[test]
fn ap_is_engaged_for_a_p_call() {
    assert!(engaged_as("JL1NIE/P"));
}

fn engaged_as(me: &str) -> bool {
    let mut e = engine(Far::hunter("W1AW", "FN31", 0, 1_000.0), -10.0);
    send(&mut e, &format!("me {me} PM95"));
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    let mut engaged = false;
    for i in 0..8 {
        e.step_slot((START + 15 * i) * 1000);
        engaged |= e.ap_active();
    }
    assert!(!e.logged.is_empty(), "{me}: the contact itself runs");
    engaged
}

/// The operator is told when the rung is off (#792 step 2): a `/P` MyCall beside a `/R` partner holds in no type 1 or 2 message, so `ApContext::new` is `None`; the status
/// (`state.json`'s `qso.ap`) says `off` while the partner is being called and `on` for a context that exists. **Fails if** the rung goes off silently again.
#[test]
fn the_status_says_when_the_ap_rung_is_off() {
    use mfsk_app_shared_hosttest::web_ui::ApRung;
    let rung = |me: &str, partner: &str| {
        let mut e = engine(Far::silent(), -10.0);
        send(&mut e, &format!("me {me} PM95"));
        send(&mut e, &format!("sim CQ {partner} FN31"));
        send(&mut e, &format!("call {partner}"));
        send(&mut e, "arm 40");
        let mut seen = Vec::new();
        for i in 0..6 {
            e.step_slot((START + 15 * i) * 1000);
            seen.push(e.session.snapshot().ap);
        }
        seen
    };
    assert!(rung("JL1NIE/P", "W1AW").contains(&ApRung::On));
    let off = rung("JL1NIE/P", "W1AW/R");
    assert!(off.contains(&ApRung::Off), "{off:?}");
    assert!(!off.contains(&ApRung::On), "{off:?}");
}

/// What the AP buys, measured: the same eight noise seeds at -20 dB (2500 Hz), a standard call, our CQ answered by a station that calls, runs its report and signs off. With the
/// partner's context the decoder finds more of the far station's messages than without. Measured 2026-12-08: 27 / 21 over twelve seeds (here eight, fewer to keep the run short).
#[test]
fn the_ap_context_finds_more_at_minus_20_db() {
    let decoded = |ap: bool| {
        let mut n = 0;
        let mut engaged = false;
        for seed in 1..=8 {
            let mut e = Engine::new(
                Box::new(VirtualClock::new(START * 1_000_000_000)),
                Box::new(SimAir::new(
                    seed,
                    -20.0,
                    Far::hunter("W1AW", "FN31", 0, 1_000.0),
                )),
            );
            e.ap_enabled = ap;
            send(&mut e, "me JL1NIE PM95");
            send(&mut e, "cq 1");
            send(&mut e, "arm 40");
            for i in 0..14 {
                e.step_slot((START + 15 * i) * 1000);
                engaged |= e.ap_active();
            }
            n += e.decodes.len();
        }
        assert!(engaged, "the context was never set (ap {ap})");
        n
    };
    let (on, off) = (decoded(true), decoded(false));
    println!("-20 dB, eight seeds: {on} decoded with the AP context, {off} without");
    assert!(on > off, "{on} with, {off} without");
}

/// A far station that keeps calling after its contact is logged again (the activator's own dupe rule, as decided).
#[test]
fn a_caller_that_repeats_is_logged_again() {
    let mut far = Far::hunter("W1AW", "FN31", 0, 1_000.0);
    far.repeat = true;
    let mut e = engine(far, -10.0);
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 16);
    assert!(e.logged.len() >= 2, "{:?}", texts(&e));
    assert_eq!(e.session.activation().logged as usize, e.logged.len());
    assert!(e.logged.iter().all(|l| l.rec.call.as_str() == "W1AW"));
}

/// A phone that has stopped reading is dropped by the publisher and does not move the slot path: the same run with a stalled subscriber and a full event queue sends and
/// logs exactly what the run without any display did.
#[test]
fn a_stalled_display_does_not_move_the_decisions() {
    // run on a thread with a deadline: a slot path that waited on the display would hang, and a hang must be a failure
    let (done_tx, done_rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let (hub, events) = Hub::spawn();
        // a subscriber with room for one message that never reads
        let (_first, _rx) = hub.subscribe(0, 1);
        let mut e = engine(Far::hunter("W1AW", "FN31", 0, 1_000.0), -10.0);
        let (_cmd_tx, cmd_rx) = sync_channel(4);
        e.attach(cmd_rx, events);
        send(&mut e, "me JL1NIE/P PM95");
        send(&mut e, "cq 1");
        send(&mut e, "arm 40");
        run(&mut e, START, 12);
        // give the publisher a moment to drain, then: the stalled subscriber was dropped, not waited for
        for _ in 0..100 {
            if hub.subscribers() == 0 {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let _ = done_tx.send((
            e.tx_log.clone(),
            e.logged.len(),
            hub.subscribers(),
            hub.dropped_clients(),
        ));
    });
    let (tx_log, logged, subs, dropped) = done_rx
        .recv_timeout(std::time::Duration::from_secs(30))
        .expect("the slot path waited on a display that was not reading");
    let (base_tx, base_logged) = baseline();
    assert_eq!(&tx_log, base_tx);
    assert_eq!(logged, base_logged.len());
    assert_eq!(subs, 0);
    assert!(dropped >= 1);
}

/// A clock that, the first time the engine waits past `at_ns`, queues one command line as if the operator's thumb came down then (the engine reads its queue every 100 ms of a keyed slot).
struct ThumbClock {
    inner: VirtualClock,
    at_ns: i64,
    line: Option<(
        String,
        std::sync::mpsc::SyncSender<mfsk_portable::engine::CmdReq>,
    )>,
}

impl mfsk_portable::clock::Clock for ThumbClock {
    fn now_ns(&self) -> i64 {
        self.inner.now_ns()
    }

    fn wait_until(&mut self, ns: i64) {
        if ns >= self.at_ns
            && let Some((line, tx)) = self.line.take()
        {
            let (reply, _rx) = sync_channel(1);
            tx.send(mfsk_portable::engine::CmdReq { line, reply })
                .unwrap();
        }
        self.inner.wait_until(ns);
    }
}

/// Halt while our frame is on the air: the record says it was aborted, and the far station never heard it (it answers a CQ that was cut, only if the abort is ignored).
#[test]
fn a_halt_during_our_keyed_slot_drops_the_frame() {
    let (cmd_tx, cmd_rx) = sync_channel(4);
    // our CQ goes out in the slot at START+15; the thumb comes down 4 s into it
    let at = (START + 15) * 1_000_000_000 + 4_000_000_000;
    let clock = ThumbClock {
        inner: VirtualClock::new(START * 1_000_000_000),
        at_ns: at,
        line: Some(("disarm".into(), cmd_tx)),
    };
    let mut e = Engine::new(
        Box::new(clock),
        Box::new(SimAir::new(
            1,
            -10.0,
            Far::hunter("W1AW", "FN31", 0, 1_000.0),
        )),
    );
    let (_h, events) = Hub::spawn();
    e.attach(cmd_rx, events);
    e.command("me JL1NIE/P PM95").unwrap();
    e.command("cq 1").unwrap();
    e.command("arm 40").unwrap();
    run(&mut e, START, 6);
    assert_eq!(e.tx_log.len(), 1, "{:?}", texts(&e));
    assert!(
        e.tx_log[0].aborted,
        "the frame on the air was not marked aborted"
    );
    assert!(
        e.decodes.is_empty(),
        "the far station answered a CQ that was cut off: {:?}",
        e.decodes
    );
}

/// The page's buttons work while the engine waits for a slot (up to a slot and a half at the start): the answer comes at once, not with the slot (the server gives up after 3 s, and the
/// line would have been carried out after that).
#[test]
fn a_command_is_answered_while_the_first_slot_is_waited_for() {
    use mfsk_portable::clock::PacedClock;
    let mut e = Engine::new(
        Box::new(PacedClock::from((START - 5) * 1_000_000_000, 1.0)),
        Box::new(SimAir::new(1, -10.0, Far::silent())),
    );
    let (cmd_tx, cmd_rx) = std::sync::mpsc::sync_channel(4);
    let (events, _rx) = std::sync::mpsc::sync_channel(64);
    e.attach(cmd_rx, events);
    std::thread::spawn(move || e.step_slot(START * 1000));
    let (reply, answer) = std::sync::mpsc::sync_channel(1);
    cmd_tx
        .send(CmdReq {
            line: "me JL1NIE/P PM95".into(),
            reply,
        })
        .unwrap();
    assert_eq!(
        answer.recv_timeout(std::time::Duration::from_secs(2)),
        Ok(Ok("ok".to_string()))
    );
}

/// What a `/P` call costs, measured (2026-12-08, before `ApContext` took `/P`; after it, 2026-12-09, the same run gives 11 / 8: `activation_qso_sweep` has more seeds): the same sixteen noise seeds at -20.5 dB (2500 Hz), our CQ answered by a station that calls, twenty slots. `JL1NIE/P` is a compound
/// call, so neither the AP nor (on the other side, not simulated here) the partner's can be aimed (`ap_is_not_engaged_for_a_compound_call`). Completed QSOs: standard call 11 / 16,
/// `/P` 5 / 16; at -20 dB 15 / 11, at -21 dB 3 / 0, and the same at -19 dB or stronger. Seeds this few move the borderline numbers; the test asserts the direction only.
/// **Not all of it is the AP**: with the standard call's AP forced off the same seeds give 8 / 16, so about half the gap (11 -> 8) is the AP and the rest (8 -> 5) is not accounted for
/// (the noise differs by message, sixteen seeds, or the type-2 message itself: not separated here). The test measures the cost of a `/P` call as a whole, not the AP's share.
#[test]
fn a_p_call_completes_fewer_qsos_at_minus_20_5_db() {
    let completed = |me: &str| {
        let mut n = 0;
        for seed in 1..=16 {
            let mut e = Engine::new(
                Box::new(VirtualClock::new(START * 1_000_000_000)),
                Box::new(SimAir::new(
                    seed,
                    -20.5,
                    Far::hunter("W1AW", "FN31", 0, 1_000.0),
                )),
            );
            send(&mut e, &format!("me {me} PM95"));
            send(&mut e, "cq 1");
            send(&mut e, "arm 40");
            run(&mut e, START, 20);
            n += !e.logged.is_empty() as usize;
        }
        n
    };
    let (std, portable) = (completed("JL1NIE"), completed("JL1NIE/P"));
    println!("-20.5 dB, sixteen seeds: {std} QSOs with a standard call, {portable} with /P");
    assert!(
        std > portable,
        "{std} with a standard call, {portable} with /P"
    );
}

/// FT4: the same QSO through FT4's 7.5 s slots, its own cells flow (emit at 5.9 s, SIC at 6.0 s) and its own encoder, at -10 dB. Our frames are in the odd slots (7.5 s + 15 s k),
/// the contact is logged once, and the files say FT4.
#[test]
fn an_ft4_cq_is_answered_and_logged() {
    let d = std::env::temp_dir().join(format!("mfskp-{}-ft4", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    let mut e = Engine::new(
        Box::new(VirtualClock::new(START * 1_000_000_000)),
        Box::new(SimAir::new(
            1,
            -10.0,
            Far::hunter("W1AW", "FN31", 0, 1_000.0),
        )),
    )
    .with_logbook(mfsk_portable::logbook::Logbook::open(&d));
    send(&mut e, "proto ft4");
    assert_eq!(e.proto(), mfsk_portable::air::Proto::Ft4);
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    for i in 0..16 {
        e.step_slot(START * 1000 + i * 7_500);
    }
    let t = texts(&e);
    assert_eq!(t[0], "CQ JL1NIE/P PM95");
    assert!(t[1].starts_with("W1AW JL1NIE/P -"), "{t:?}");
    assert_eq!(t[2], "W1AW JL1NIE/P RR73", "{t:?}");
    assert_eq!(e.logged.len(), 1, "{t:?}");
    assert!(e.logged[0].sent);
    // our slots: the odd ones of the 7.5 s grid, so 15 s apart
    for x in &e.tx_log {
        assert_eq!((x.slot_ms - START * 1000) % 15_000, 7_500, "{x:?}");
    }
    let adi = mfsk_portable::logbook::list_files(&d)
        .into_iter()
        .find(|f| f.0.ends_with(".adi"))
        .expect("an ADIF file")
        .0;
    let a = std::fs::read_to_string(d.join(&adi)).unwrap();
    assert!(
        a.contains("<mode:4>MFSK") && a.contains("<submode:3>FT4"),
        "{a}"
    );
    let all = std::fs::read_to_string(d.join("ALL-20261208.TXT")).unwrap();
    assert!(
        all.lines().any(|l| l.contains(" Rx FT4 ")) && all.lines().any(|l| l.contains(" Tx FT4 ")),
        "{all}"
    );
    assert!(!all.contains(" FT8 "), "{all}");
    let _ = std::fs::remove_dir_all(&d);
}

/// The precision guard for FT4 (principle 5): its SIC passes are the phantom-prone part. Our CQ on a noise floor, nobody answering, 40 slots (five minutes... of 7.5 s): nothing decoded, nothing logged.
#[test]
fn ft4_noise_only_logs_nothing() {
    let mut e = engine(Far::silent(), -10.0);
    send(&mut e, "proto ft4");
    send(&mut e, "me JL1NIE PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    for i in 0..40 {
        e.step_slot(START * 1000 + i * 7_500);
    }
    assert!(e.decodes.is_empty(), "phantom decodes: {:?}", e.decodes);
    assert!(e.logged.is_empty());
    assert!(
        !e.tx_log.is_empty() && e.tx_log.iter().all(|t| t.text == "CQ JL1NIE PM95"),
        "{:?}",
        texts(&e)
    );
}

/// `proto` changes the protocol only with the machines off (a half-way QSO of one mode means nothing in the other), switches both ways, and a source with only FT8 slots refuses FT4.
#[test]
fn proto_is_switched_only_when_nothing_runs_and_only_where_the_source_has_it() {
    let mut e = engine(Far::silent(), -10.0);
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    assert!(
        e.command("proto ft4").unwrap_err().contains("stop"),
        "while a CQ runs"
    );
    assert_eq!(e.proto(), mfsk_portable::air::Proto::Ft8);
    send(&mut e, "stop");
    send(&mut e, "proto ft4");
    assert_eq!(e.session.timing(), mfsk_app_shared_hosttest::tx_plan::FT4);
    send(&mut e, "proto ft8");
    assert_eq!(e.session.timing(), mfsk_app_shared_hosttest::tx_plan::FT8);
    assert!(e.command("proto ft5").is_err());
    let mut w = Engine::new(
        Box::new(VirtualClock::new(START * 1_000_000_000)),
        Box::new(mfsk_portable::air::WavAir::from_slots(vec![vec![
            0;
            120_000
        ]])),
    );
    assert!(
        w.command("proto ft4")
            .unwrap_err()
            .contains("FT8 slots only")
    );
    assert_eq!(w.proto(), mfsk_portable::air::Proto::Ft8);
}

/// A simulated far station seen as a radio: `live` (the audio is read in chunks, the slot's peak is not known beforehand), and the calls a transmitter gets are recorded.
struct AsRadio {
    inner: SimAir,
    slot: Vec<i16>,
    at: usize,
    calls: std::sync::Arc<std::sync::Mutex<Vec<String>>>,
}
impl Air for AsRadio {
    fn slot(&mut self, _: i64) -> Vec<i16> {
        Vec::new()
    }
    fn live(&self) -> bool {
        true
    }
    fn chunk(&mut self, slot_ms: i64, n: usize) -> Vec<i16> {
        if self.at == 0 || self.at >= self.slot.len() {
            self.slot = self.inner.slot(slot_ms);
            self.at = 0;
        }
        let c = self.slot[self.at..(self.at + n).min(self.slot.len())].to_vec();
        self.at += n;
        c
    }
    fn tx_start(&mut self, slot_ms: i64, text: &str, proto: Proto, hz: f32) -> Result<(), String> {
        self.calls
            .lock()
            .unwrap()
            .push(format!("start {slot_ms} {proto:?} {hz:.0} {text}"));
        Ok(())
    }
    fn tx_abort(&mut self) {
        self.calls.lock().unwrap().push("abort".into());
    }
    fn set_dial(&mut self, hz: u32) -> Result<(), String> {
        self.calls.lock().unwrap().push(format!("dial {hz}"));
        Ok(())
    }
    fn transmitted(&mut self, slot_ms: i64, text: &str) {
        self.inner.transmitted(slot_ms, text)
    }
    fn slot_over(&mut self, slot_ms: i64) {
        self.at = 0;
        self.inner.slot_over(slot_ms)
    }
    fn set_proto(&mut self, p: Proto) -> Result<(), String> {
        self.inner.set_proto(p)
    }
    fn name(&self) -> &'static str {
        "radio"
    }
}

fn radio_engine(snr: f64) -> (Engine, std::sync::Arc<std::sync::Mutex<Vec<String>>>) {
    let calls = std::sync::Arc::new(std::sync::Mutex::new(vec![]));
    let r = AsRadio {
        inner: SimAir::new(1, snr, Far::hunter("W1AW", "FN31", 0, 1_000.0)),
        slot: vec![],
        at: 0,
        calls: calls.clone(),
    };
    let e = Engine::new(
        Box::new(VirtualClock::new(START * 1_000_000_000)),
        Box::new(r),
    );
    (e, calls)
}

/// A live source: audio read in chunks and the decoder's gain from the slot before, yet the QSO completes (the first slot of a parity is mis-scaled at worst); the radio is told to key
/// in our slots only, with our frequency, the dial goes to it first, and a Halt cuts the frame on the air.
#[test]
fn a_live_source_completes_a_qso_and_is_keyed_in_our_slots() {
    let (mut e, calls) = radio_engine(-10.0);
    send(&mut e, "dial 7074000");
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 8);
    let t = texts(&e);
    assert_eq!(t[0], "CQ JL1NIE/P PM95");
    assert_eq!(e.logged.len(), 1, "{t:?}");
    let c = calls.lock().unwrap().clone();
    assert_eq!(c[0], "dial 7074000", "the radio is told first");
    let starts: Vec<&String> = c.iter().filter(|l| l.starts_with("start")).collect();
    assert_eq!(starts.len(), e.tx_log.len(), "{c:?}");
    assert!(
        starts[0].contains("Ft8") && starts[0].ends_with("CQ JL1NIE/P PM95"),
        "{starts:?}"
    );
    for (s, x) in starts.iter().zip(&e.tx_log) {
        assert!(s.contains(&format!("start {} ", x.slot_ms)), "{s} {x:?}");
        assert_eq!((x.slot_ms - START * 1000) % 30_000, 15_000, "our parity");
    }
    // Halt mid-frame: the radio is told to stop
    send(&mut e, "cq 1");
    let before = calls.lock().unwrap().len();
    send(&mut e, "disarm");
    assert!(
        calls.lock().unwrap()[before..].iter().any(|l| l == "abort"),
        "{:?}",
        calls.lock().unwrap()
    );
}

/// A refused frame (the radio would not key) is not counted as heard by anyone and says so in the log: it is marked aborted.
#[test]
fn a_frame_the_radio_refused_is_marked_not_sent() {
    struct Refuse(AsRadio);
    impl Air for Refuse {
        fn slot(&mut self, s: i64) -> Vec<i16> {
            self.0.slot(s)
        }
        fn live(&self) -> bool {
            true
        }
        fn chunk(&mut self, s: i64, n: usize) -> Vec<i16> {
            self.0.chunk(s, n)
        }
        fn tx_start(&mut self, _: i64, _: &str, _: Proto, _: f32) -> Result<(), String> {
            Err("PTT on: no answer".into())
        }
        fn slot_over(&mut self, s: i64) {
            self.0.slot_over(s)
        }
        fn transmitted(&mut self, s: i64, t: &str) {
            self.0.transmitted(s, t)
        }
        fn name(&self) -> &'static str {
            "radio"
        }
    }
    let calls = std::sync::Arc::new(std::sync::Mutex::new(vec![]));
    let inner = AsRadio {
        inner: SimAir::new(1, -10.0, Far::hunter("W1AW", "FN31", 0, 1_000.0)),
        slot: vec![],
        at: 0,
        calls,
    };
    let d = std::env::temp_dir().join(format!("mfskp-refuse-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    let mut e = Engine::new(
        Box::new(VirtualClock::new(START * 1_000_000_000)),
        Box::new(Refuse(inner)),
    )
    .with_logbook(mfsk_portable::logbook::Logbook::open(&d));
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 8);
    assert!(
        !e.tx_log.is_empty() && e.tx_log.iter().all(|t| t.aborted),
        "{:?}",
        e.tx_log
    );
    assert!(e.logged.is_empty(), "the far station never heard us");
    // `ALL.TXT` holds what went out
    drop(e);
    let all = std::fs::read_to_string(d.join("ALL-20261208.TXT")).unwrap_or_default();
    assert!(!all.contains(" Tx "), "{all}");
    let _ = std::fs::remove_dir_all(&d);
}

/// QSOs completed by an activator's CQ, by MyCall form, AP and SNR (2500 Hz): our CQ answered by a station that calls, twenty slots, `SEEDS` noise seeds. Our receive side only:
/// the simulated far station does not decode, so its own loss (it cannot aim an AP at a `/P` or `/1` call either, in WSJT-X's standard decoder) is not in it. A measurement,
/// prints a table; `--ignored --nocapture`. `/P no-ap` is the board before `ApContext` took `/P` (no context). Numbers: `docs/notes/ACTIVATION_AP_DESIGN.md`.
#[test]
#[ignore = "measurement, prints; run with --release --ignored --nocapture"]
fn activation_qso_sweep() {
    const SEEDS: u64 = 48;
    let completed = |me: &str, ap: bool, snr: f64| {
        let mut n = 0;
        for seed in 1..=SEEDS {
            let mut e = Engine::new(
                Box::new(VirtualClock::new(START * 1_000_000_000)),
                Box::new(SimAir::new(
                    seed,
                    snr,
                    Far::hunter("W1AW", "FN31", 0, 1_000.0),
                )),
            );
            e.ap_enabled = ap;
            send(&mut e, &format!("me {me} PM95"));
            send(&mut e, "cq 1");
            send(&mut e, "arm 40");
            run(&mut e, START, 20);
            n += !e.logged.is_empty() as usize;
        }
        n
    };
    println!("QSOs completed of {SEEDS} (CQ answered, 20 slots)");
    println!(
        "{:>6} | {:>14} {:>14} {:>14} {:>14}",
        "SNR", "JL1NIE ap", "JL1NIE no-ap", "/P ap", "/P no-ap"
    );
    for snr in [-20.0, -20.5, -21.0] {
        let row: Vec<usize> = std::thread::scope(|sc| {
            let hs: Vec<_> = [
                ("JL1NIE", true),
                ("JL1NIE", false),
                ("JL1NIE/P", true),
                ("JL1NIE/P", false),
            ]
            .into_iter()
            .map(|(me, ap)| sc.spawn(move || completed(me, ap, snr)))
            .collect();
            hs.into_iter().map(|h| h.join().unwrap()).collect()
        });
        println!(
            "{snr:>6} | {:>14} {:>14} {:>14} {:>14}",
            row[0], row[1], row[2], row[3]
        );
    }
}

/// A `/digit` activator (`JL1NIE/1`, the usual call in Japan) calls CQ and a standard station answers: the messages are WSJT-X's forms for a hashed call (`CQ CALL`, `HIS <MY> -10`,
/// `<HIS> MY RR73`, #792 step 3.1), packed as type 4 / 1, decoded for real, and the contact completes. **Fails if** the QSO stalls for want of a form or a hash that does not resolve
/// (the partner's `<JL1NIE/1> W1AW FN31` reads `<...> W1AW FN31` unless the decoder was told the call). The AP rung is on for it once a partner is known (`ApContext` holds a hashed call, step 3.2).
#[test]
fn a_digit_call_completes_a_qso_with_a_standard_station() {
    use mfsk_app_shared_hosttest::web_ui::ApRung;
    let mut e = engine(Far::hunter("W1AW", "FN31", 0, 1_000.0), -10.0);
    send(&mut e, "me JL1NIE/1 PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    let mut rung = Vec::new();
    for i in 0..8 {
        e.step_slot((START + 15 * i) * 1000);
        rung.push(e.session.snapshot().ap);
    }
    let tx = texts(&e);
    assert_eq!(tx[0], "CQ JL1NIE/1", "{tx:?}");
    assert!(tx[1].starts_with("W1AW <JL1NIE/1> "), "the report: {tx:?}");
    assert_eq!(tx[2], "<W1AW> JL1NIE/1 RR73", "{tx:?}");
    assert_eq!(e.logged.len(), 1, "tx {tx:?}, decodes {:?}", e.decodes);
    assert_eq!(e.logged[0].rec.call.as_str(), "W1AW");
    assert!(e.logged[0].sent, "the closing message went out");
    // the decoder's QSO context holds a hashed MyCall (#792 step 3.2), so the rung is on once a partner is known
    assert!(rung.contains(&ApRung::On), "{rung:?}");
    // a standard station's decodes read with the hash resolved: the partner never shows as `<...>`
    assert!(
        e.decodes.iter().all(|(_, t)| !t.contains("<...>")),
        "{:?}",
        e.decodes
    );
}

/// The other half (#792 step 3.1): a standard activator (`JL1NIE`) is answered by a `/digit` station (`W1AW/1`). Its messages are WSJT-X's forms for a hashed call: `<JL1NIE> W1AW/1` (no grid, type 4),
/// `JL1NIE <W1AW/1> R-10` and `<W1AW/1> ...`; ours to it `<W1AW/1> JL1NIE -14` and `W1AW/1 <JL1NIE> RR73`. **Fails if** the QSO stalls (a caller with no grid is not answered, or a hash does not resolve).
#[test]
fn a_standard_activator_completes_a_qso_with_a_digit_station() {
    let mut e = engine(Far::hunter("W1AW/1", "FN31", 0, 1_000.0), -10.0);
    send(&mut e, "me JL1NIE PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 8);
    println!("tx:      {:?}", texts(&e));
    println!("decodes: {:?}", e.decodes);
    assert_eq!(
        e.logged.len(),
        1,
        "tx {:?}, decodes {:?}",
        texts(&e),
        e.decodes
    );
    assert_eq!(e.logged[0].rec.call.as_str(), "W1AW/1");
}

/// A pile-up of twenty in virtual time: every contact in our log is in the partner's, nobody is logged twice, and the target ends the run.
#[test]
fn a_crowd_is_worked_to_the_target() {
    let crowd = mfsk_portable::air::Crowd::new(3);
    let callers = crowd.callers();
    let mut e = Engine::new(
        Box::new(VirtualClock::new(START * 1_000_000_000)),
        Box::new(crowd),
    );
    for l in ["me JL1NIE/P PM95", "target 20", "cq 1 POTA", "arm 400"] {
        send(&mut e, l);
    }
    run(&mut e, START, 240);
    let callers = callers.lock().unwrap();
    let logged: Vec<&str> = e.logged.iter().map(|l| l.rec.call.as_str()).collect();
    println!(
        "{} contacts in {} transmissions; {} stations came, {} left, {} missed an RR73",
        logged.len(),
        e.tx_log.len(),
        callers.len(),
        callers.iter().filter(|c| c.left).count(),
        callers.iter().filter(|c| c.missed_rr73).count()
    );
    assert_eq!(logged.len(), 20, "{logged:?}");
    let mut once = logged.clone();
    once.sort();
    once.dedup();
    assert_eq!(once.len(), logged.len(), "logged twice: {logged:?}");
    for c in &logged {
        let far = callers
            .iter()
            .find(|f| f.call == *c)
            .unwrap_or_else(|| panic!("{c} was never there"));
        // the last partner's RR73 may be the run's last frame
        assert!(
            far.logged || far.left,
            "{c} is in our log and not in theirs: {far:?}"
        );
    }
    assert_eq!(e.session.activation().logged, 20);
}
