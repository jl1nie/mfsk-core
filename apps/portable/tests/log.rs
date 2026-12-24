//! The log on disk and its download: an ADIF file per activation, an `ALL.TXT` per day, written as the QSO runs and read back over HTTP.
//!
//! Closed loops decode for real: `--release`.
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::PathBuf;
use std::sync::mpsc::sync_channel;
use std::time::Duration;

use mfsk_portable::air::{Far, SimAir};
use mfsk_portable::clock::VirtualClock;
use mfsk_portable::engine::{CmdReq, Engine};
use mfsk_portable::logbook::Logbook;
use mfsk_portable::server::{Hub, Server};

/// 2026-12-08 12:00:00 UTC.
const START: i64 = 1_796_731_200;

fn dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("mfskp-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn engine(far: Far, log: Logbook) -> Engine {
    Engine::new(
        Box::new(VirtualClock::new(START * 1_000_000_000)),
        Box::new(SimAir::new(1, -10.0, far)),
    )
    .with_logbook(log)
}

fn send(e: &mut Engine, line: &str) {
    e.command(line)
        .unwrap_or_else(|err| panic!("{line}: {err}"));
}

fn run(e: &mut Engine, from: i64, slots: i64) {
    for i in 0..slots {
        e.step_slot((from + 15 * i) * 1000);
    }
    // the card is written by its own thread
    assert!(e.logbook_mut().unwrap().flush(Duration::from_secs(10)));
}

fn read(d: &std::path::Path, name: &str) -> String {
    std::fs::read_to_string(d.join(name)).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn names(d: &std::path::Path) -> Vec<String> {
    mfsk_portable::logbook::list_files(d)
        .into_iter()
        .map(|f| f.0)
        .collect()
}

/// One CQ contact: the ADIF record names the partner, the reports, the time, our call and the reference; `ALL.TXT` has every decode and transmission in WSJT-X's layout.
#[test]
fn a_contact_is_in_the_adif_and_every_message_in_all_txt() {
    let d = dir("one");
    let mut e = engine(Far::hunter("W1AW", "FN31", 0, 1_000.0), Logbook::open(&d));
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "ref POTA JA-0001");
    send(&mut e, "dial 14074000");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 8);
    assert_eq!(e.logged.len(), 1);

    let files = names(&d);
    let adi = files
        .iter()
        .find(|n| n.ends_with(".adi"))
        .expect("an ADIF file");
    assert!(
        adi.starts_with("activation-20261208-") && adi.ends_with("-JL1NIE_P.adi"),
        "{adi}"
    );
    let a = read(&d, adi);
    assert!(a.starts_with("ADIF Export\n<adif_ver:5>3.1.4"), "{a}");
    assert_eq!(a.matches("<eor>").count(), 1, "{a}");
    for want in [
        "<call:4>W1AW",
        "<gridsquare:4>FN31",
        "<mode:3>FT8",
        "<station_callsign:8>JL1NIE/P",
        "<my_gridsquare:4>PM95",
        "<my_pota_ref:7>JA-0001",
        "<qso_date:8>20261208",
        "<band:3>20m",
        "<freq:9>14.074000",
    ] {
        assert!(a.contains(want), "{want} not in {a}");
    }
    assert!(!a.contains("my_sota_ref"), "{a}");

    let all = read(&d, "ALL-20261208.TXT");
    let rx = all.lines().filter(|l| l.contains(" Rx FT8 ")).count();
    let tx = all.lines().filter(|l| l.contains(" Tx FT8 ")).count();
    assert!(rx >= 3 && tx >= 3, "rx {rx}, tx {tx}:\n{all}");
    assert!(
        all.lines().any(|l| l.starts_with("261208_1200")
            && l.ends_with("JL1NIE/P W1AW FN31")
            && l.contains("14.074")),
        "{all}"
    );
    assert!(
        all.lines()
            .any(|l| l.contains(" Tx FT8 ") && l.ends_with("CQ JL1NIE/P PM95")),
        "{all}"
    );
    let _ = std::fs::remove_dir_all(&d);
}

/// A contact decided while dry is not one the partner completed: the engine keeps it in memory (`Logged.sent` false) and writes nothing to the ADIF.
#[test]
fn a_contact_whose_closing_message_was_not_sent_is_not_written() {
    let d = dir("dry");
    let mut e = engine(Far::hunter("W1AW", "FN31", 0, 1_000.0), Logbook::open(&d));
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 4);
    send(&mut e, "disarm");
    run(&mut e, START + 60, 8);
    assert!(
        !e.logged.is_empty() && e.logged.iter().all(|l| !l.sent),
        "the contact was decided dry"
    );
    assert!(
        names(&d).iter().all(|n| !n.ends_with(".adi")),
        "{:?}",
        names(&d)
    );
    let _ = std::fs::remove_dir_all(&d);
}

/// One station that works us again and again: the running count reaches the target and stops the CQ, while SOTA and POTA have one contact. After a restart the counts come back from
/// the log on the card once the station and the reference are given again; under another reference, or before one is given, they are not there.
#[test]
fn the_award_counts_leave_repeats_out_and_come_back_after_a_restart() {
    use mfsk_app_shared_hosttest::web_ui::QsoRole;
    use mfsk_portable::tally::Counts;
    let one = Counts { sota: 1, pota: 1 };
    let d = dir("award");
    let mut far = Far::hunter("W1AW", "FN31", 0, 1_000.0);
    far.repeat = true;
    let mut e = engine(far, Logbook::open(&d));
    for l in [
        "me JL1NIE/P PM95",
        "ref POTA JP-0001",
        "dial 7074000",
        "target 3",
        "cq 1 POTA",
        "arm 200",
    ] {
        send(&mut e, l);
    }
    run(&mut e, START, 40);
    assert_eq!(e.session.activation().logged, 3, "the target");
    assert_eq!(e.session.snapshot().role, QsoRole::Off, "it stopped the CQ");
    assert_eq!(e.counts(), one);

    drop(e);
    let mut e = engine(Far::silent(), Logbook::open(&d));
    run(&mut e, START + 15 * 40, 1);
    assert_eq!(e.counts(), Counts::default(), "no station is set yet");
    send(&mut e, "me JL1NIE/P PM95");
    assert_eq!(e.counts(), Counts::default(), "no reference is set yet");
    send(&mut e, "ref POTA JP-0002");
    assert_eq!(e.counts(), Counts::default(), "another park");
    send(&mut e, "ref POTA JP-0001");
    assert_eq!(e.counts(), one);
    assert_eq!(e.session.activation().logged, 0);
    drop(e);
    let _ = std::fs::remove_dir_all(&d);
}

/// `reset` starts a new activation: its first contact opens a second file, and the first is left as it was.
#[test]
fn reset_starts_a_new_adif_file() {
    let d = dir("reset");
    let mut far = Far::hunter("W1AW", "FN31", 0, 1_000.0);
    far.repeat = true;
    let mut e = engine(far, Logbook::open(&d));
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 80");
    run(&mut e, START, 8);
    let first = names(&d)
        .into_iter()
        .find(|n| n.ends_with(".adi"))
        .expect("a file");
    let before = read(&d, &first);
    send(&mut e, "stop");
    send(&mut e, "reset");
    send(&mut e, "cq 1");
    send(&mut e, "arm 80");
    run(&mut e, START + 15 * 8, 14);
    let adis: Vec<String> = names(&d)
        .into_iter()
        .filter(|n| n.ends_with(".adi"))
        .collect();
    assert_eq!(adis.len(), 2, "{adis:?}");
    assert_eq!(
        read(&d, &first),
        before,
        "the first activation's file changed"
    );
    let _ = std::fs::remove_dir_all(&d);
}

/// The card is missing, read-only or full: the writes fail, are counted, and the QSO goes on to its end.
#[test]
fn a_log_that_cannot_be_written_does_not_stop_the_qso() {
    let d = dir("nocard");
    std::fs::create_dir_all(&d).unwrap();
    // a regular file where the log directory should be: create_dir_all fails under it
    let blocker = d.join("sd");
    std::fs::write(&blocker, b"not a directory").unwrap();
    let mut e = engine(
        Far::hunter("W1AW", "FN31", 0, 1_000.0),
        Logbook::open(blocker.join("logs")),
    );
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 40");
    run(&mut e, START, 8);
    assert_eq!(e.logged.len(), 1, "the contact itself must still happen");
    assert!(
        e.logbook().unwrap().errors() >= 4,
        "{} errors",
        e.logbook().unwrap().errors()
    );
    // the card is back: the next record takes the contact with it
    std::fs::remove_file(&blocker).unwrap();
    run(&mut e, START + 15 * 8, 1);
    let adi: Vec<String> = names(&blocker.join("logs"))
        .into_iter()
        .filter(|n| n.ends_with(".adi"))
        .collect();
    assert_eq!(adi.len(), 1, "the contact is lost: {adi:?}");
    let a = read(&blocker.join("logs"), &adi[0]);
    assert_eq!(a.matches("<call:4>W1AW").count(), 1, "{a}");
    let _ = std::fs::remove_dir_all(&d);
}

/// A card that hangs until the queue is full: `ALL.TXT` lines are lost and counted, the contacts are all written once it goes on, in order.
#[test]
#[cfg(unix)]
fn a_full_queue_loses_lines_and_no_contact() {
    use mfsk_app_shared_hosttest::adif::Qso;
    let d = dir("full");
    std::fs::create_dir_all(&d).unwrap();
    let fifo = d.join("ALL-20261208.TXT");
    let made = std::process::Command::new("mkfifo")
        .arg(&fifo)
        .status()
        .unwrap();
    assert!(made.success());
    let mut log = Logbook::open(&d);
    for _ in 0..mfsk_portable::logbook::QUEUE + 100 {
        log.all_txt(START, "a line\n");
    }
    assert!(log.errors() >= 90, "{} lines counted", log.errors());
    for i in 0..5 {
        log.contact(&Qso {
            call: ["W1AW", "K1ABC", "JA1XYZ", "VK3ABC", "G4ABC"][i as usize],
            grid: "FN31",
            mode: "FT8",
            rst_sent: -10,
            rst_rcvd: Some(-10),
            on_unix: START + 60 * i,
            off_unix: START + 60 * i + 45,
            dial_hz: None,
            my_call: "JL1NIE/P",
            my_grid: "PM95",
            my_sota_ref: None,
            my_pota_ref: None,
        });
    }
    // open for both ends and kept so: the writer opens it once a line, and what it wrote (7 KB) stays in the pipe
    let reader = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(&fifo)
        .unwrap();
    assert!(log.flush(Duration::from_secs(20)));
    let adi: Vec<String> = names(&d)
        .into_iter()
        .filter(|n| n.ends_with(".adi"))
        .collect();
    let a = read(&d, &adi[0]);
    let at: Vec<Option<usize>> = ["W1AW", "K1ABC", "JA1XYZ", "VK3ABC", "G4ABC"]
        .iter()
        .map(|c| a.find(&format!(">{c}")))
        .collect();
    assert!(
        at.iter().all(Option::is_some) && at.is_sorted(),
        "{at:?} in {a}"
    );
    drop(log);
    drop(reader);
    let _ = std::fs::remove_dir_all(&d);
}

/// A card that stops answering in the middle of a write (here a FIFO nobody reads, which blocks its writer for ever) holds up the log's thread, not the slots: the contact runs to
/// its end, in the time it takes without a log.
#[test]
#[cfg(unix)]
fn a_card_that_hangs_does_not_hold_up_the_slots() {
    let d = dir("hang");
    std::fs::create_dir_all(&d).unwrap();
    let made = std::process::Command::new("mkfifo")
        .arg(d.join("ALL-20261208.TXT"))
        .status()
        .unwrap();
    assert!(made.success());
    let (tx, rx) = std::sync::mpsc::channel();
    let d2 = d.clone();
    std::thread::spawn(move || {
        let mut e = engine(Far::hunter("W1AW", "FN31", 0, 1_000.0), Logbook::open(&d2));
        send(&mut e, "me JL1NIE/P PM95");
        send(&mut e, "cq 1");
        send(&mut e, "arm 40");
        for i in 0..8 {
            e.step_slot((START + 15 * i) * 1000);
        }
        let _ = tx.send(e.logged.len());
    });
    // 8 slots decode in well under a second in release; the limit only tells a hang from a run
    assert_eq!(
        rx.recv_timeout(Duration::from_secs(120)),
        Ok(1),
        "the slot path waited for the card"
    );
    // let the writer go, so the thread ends
    let _ = std::fs::OpenOptions::new()
        .read(true)
        .write(true)
        .open(d.join("ALL-20261208.TXT"));
    let _ = std::fs::remove_dir_all(&d);
}

fn get(addr: SocketAddr, path: &str) -> (u16, String, Vec<u8>) {
    let mut s = TcpStream::connect(addr).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    s.write_all(format!("GET {path} HTTP/1.1\r\nHost: x\r\n\r\n").as_bytes())
        .unwrap();
    let mut out = Vec::new();
    let _ = s.read_to_end(&mut out);
    let split = out
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .map_or(out.len(), |i| i + 4);
    let head = String::from_utf8_lossy(&out[..split]).to_string();
    let code = head
        .split(' ')
        .nth(1)
        .and_then(|c| c.parse().ok())
        .unwrap_or(0);
    (code, head, out[split..].to_vec())
}

/// A phone downloads the list and each file; after more QSOs it downloads again and gets the longer file; nothing outside the log's own file names is served.
#[test]
fn the_log_is_downloaded_and_downloaded_again() {
    let d = dir("http");
    let mut far = Far::hunter("W1AW", "FN31", 0, 1_000.0);
    far.repeat = true;
    let mut e = engine(far, Logbook::open(&d));
    send(&mut e, "me JL1NIE/P PM95");
    send(&mut e, "cq 1");
    send(&mut e, "arm 80");
    run(&mut e, START, 8);

    let (hub, _events) = Hub::spawn();
    let (cmd_tx, _cmd_rx) = sync_channel::<CmdReq>(1);
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let server = Server::spawn(l, hub, cmd_tx, None, Some(d.clone()));
    let a = server.addr;
    std::fs::write(d.join("secret.txt"), b"not a log").unwrap();

    let (code, _, list) = get(a, "/logs");
    let list = String::from_utf8(list).unwrap();
    assert_eq!(code, 200);
    let adi = list
        .lines()
        .find_map(|l| l.split(' ').next().filter(|n| n.ends_with(".adi")))
        .expect("the ADIF in the list")
        .to_string();
    assert!(list.contains("ALL-20261208.TXT"), "{list}");
    assert!(!list.contains("secret"), "{list}");

    let (code, head, body) = get(a, &format!("/logs/{adi}"));
    assert_eq!(code, 200);
    assert!(
        head.contains(&format!(
            "Content-Disposition: attachment; filename=\"{adi}\""
        )),
        "{head}"
    );
    assert_eq!(body, std::fs::read(d.join(&adi)).unwrap());
    let first_len = body.len();
    assert_eq!(String::from_utf8_lossy(&body).matches("<eor>").count(), 1);

    // more contacts, then the same download again: the longer file
    run(&mut e, START + 15 * 8, 10);
    let (_, _, again) = get(a, &format!("/logs/{adi}"));
    assert!(
        again.len() > first_len,
        "{} bytes before, {} after",
        first_len,
        again.len()
    );
    assert!(String::from_utf8_lossy(&again).matches("<eor>").count() >= 2);

    assert_eq!(
        get(a, "/logs/secret.txt").0,
        404,
        "a file that is not the log's"
    );
    assert_eq!(get(a, "/logs/activation-nothere.adi").0, 404);
    for bad in ["/logs/..", "/logs/.hidden", "/logs/a/b"] {
        assert_eq!(get(a, bad).0, 400, "{bad}");
    }
    server.stop();
    let _ = std::fs::remove_dir_all(&d);

    // a server with no log directory has none to give
    let (hub, _e) = Hub::spawn();
    let (cmd_tx, _rx) = sync_channel::<CmdReq>(1);
    let none = Server::spawn(
        TcpListener::bind("127.0.0.1:0").unwrap(),
        hub,
        cmd_tx,
        None,
        None,
    );
    assert_eq!(get(none.addr, "/logs").0, 404);
    none.stop();
}
