//! The display side over real sockets: `state.json`, the `/events` stream, and the account gate on `/cmd`. A stub answers the commands (the slot path is not needed here).
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::mpsc::{SyncSender, sync_channel};
use std::time::{Duration, Instant};

use mfsk_app_shared_hosttest::web_ui::{QSO_FIELDS, Row, STATE_FIELDS};
use mfsk_portable::engine::{CmdReq, Event, StatusOwned};
use mfsk_portable::server::{Account, Hub, Server};

fn b64(s: &str) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let b = s.as_bytes();
    let mut o = String::new();
    for c in b.chunks(3) {
        let n = (c[0] as u32) << 16
            | (*c.get(1).unwrap_or(&0) as u32) << 8
            | *c.get(2).unwrap_or(&0) as u32;
        for i in 0..4 {
            if i <= c.len() {
                o.push(T[(n >> (18 - 6 * i) & 63) as usize] as char);
            } else {
                o.push('=');
            }
        }
    }
    o
}

struct Rig {
    hub: Hub,
    events: SyncSender<Event>,
    server: Server,
}

fn rig(account: Option<(&str, &str)>) -> Rig {
    let (hub, events) = Hub::spawn();
    let (cmd_tx, cmd_rx) = sync_channel::<CmdReq>(4);
    // the slot path, stubbed: `bad ...` is refused, everything else is `ok`
    std::thread::spawn(move || {
        for r in cmd_rx {
            let _ = r.reply.try_send(if r.line.starts_with("bad") {
                Err("no such thing".into())
            } else {
                Ok("ok".into())
            });
        }
    });
    let l = TcpListener::bind("127.0.0.1:0").unwrap();
    let account = account.map(|(u, p)| Account {
        user: u.into(),
        pass: p.into(),
    });
    let server = Server::spawn(l, hub.clone(), cmd_tx, account, None);
    Rig {
        hub,
        events,
        server,
    }
}

fn http(addr: std::net::SocketAddr, req: &str) -> (u16, String) {
    let mut s = TcpStream::connect(addr).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    s.write_all(req.as_bytes()).unwrap();
    let mut out = Vec::new();
    let _ = s.read_to_end(&mut out);
    let t = String::from_utf8_lossy(&out).to_string();
    let code = t
        .split(' ')
        .nth(1)
        .and_then(|c| c.parse().ok())
        .unwrap_or(0);
    let body = t.split_once("\r\n\r\n").map_or("", |(_, b)| b).to_string();
    (code, body)
}

fn post(addr: std::net::SocketAddr, line: &str, auth: Option<&str>) -> (u16, String) {
    let a = auth
        .map(|c| format!("Authorization: Basic {}\r\n", b64(c)))
        .unwrap_or_default();
    http(
        addr,
        &format!(
            "POST /cmd HTTP/1.1\r\nHost: x\r\n{a}Content-Length: {}\r\n\r\n{line}",
            line.len()
        ),
    )
}

fn row(i: u32) -> Event {
    Event::Row(Row::new(
        100 + i,
        -10,
        12,
        1000 + i as u16,
        false,
        &format!("CQ K{i}AB FN31"),
    ))
}

fn until(what: &str, mut f: impl FnMut() -> bool) {
    let t = Instant::now();
    while !f() {
        assert!(
            t.elapsed() < Duration::from_secs(5),
            "timed out waiting for {what}"
        );
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn state_json_is_served_and_carries_the_contract() {
    let r = rig(None);
    for i in 0..3 {
        r.events.send(row(i)).unwrap();
    }
    let mut st = StatusOwned::idle();
    st.partner = "W1AW".into();
    st.logged = 2;
    st.reference = Some(("POTA", "JP-0001".into()));
    st.counts = mfsk_portable::tally::Counts { sota: 3, pota: 9 };
    r.events.send(Event::Status(st)).unwrap();
    until("the rows", || {
        r.hub.state_json().contains("\"total\":3") && r.hub.state_json().contains("W1AW")
    });
    let (code, body) = http(r.server.addr, "GET /state.json HTTP/1.1\r\nHost: x\r\n\r\n");
    assert_eq!(code, 200);
    let v: serde_json::Value = serde_json::from_str(&body).unwrap();
    let mut keys: Vec<_> = v.as_object().unwrap().keys().cloned().collect();
    keys.sort();
    // the contract the Pico shares, and the counts this build adds
    let mut want: Vec<_> = STATE_FIELDS.iter().map(|s| s.to_string()).collect();
    want.push("award".into());
    want.sort();
    assert_eq!(keys, want);
    let mut qkeys: Vec<_> = v["qso"].as_object().unwrap().keys().cloned().collect();
    qkeys.sort();
    let mut qwant: Vec<_> = QSO_FIELDS.iter().map(|s| s.to_string()).collect();
    qwant.sort();
    assert_eq!(qkeys, qwant);
    assert_eq!(v["qso"]["logged"], 2);
    let award = serde_json::json!({
        "kind": "POTA", "ref": "JP-0001", "sota": 3, "sota_need": 4, "pota": 9, "pota_need": 10
    });
    assert_eq!(v["award"], award);
    // the event stream's status says the same
    let mut s = TcpStream::connect(r.server.addr).unwrap();
    s.set_read_timeout(Some(Duration::from_millis(200)))
        .unwrap();
    s.write_all(b"GET /events HTTP/1.1\r\nHost: x\r\n\r\n")
        .unwrap();
    let got = read_until(&mut s, |t| {
        t.split("event: status\ndata: ")
            .nth(1)
            .is_some_and(|d| d.contains("\n\n"))
    });
    let data = got.split("event: status\ndata: ").nth(1).unwrap();
    let v2: serde_json::Value = serde_json::from_str(data.split('\n').next().unwrap()).unwrap();
    assert_eq!(v2["award"], award);
    assert_eq!(v["rows"].as_array().unwrap().len(), 3);
    assert_eq!(v["rows"][0]["m"], "CQ K2AB FN31", "newest first");
    r.server.stop();
}

/// Reads from an open event stream until `done(text)`.
fn read_until(s: &mut TcpStream, done: impl Fn(&str) -> bool) -> String {
    let mut got = String::new();
    let mut buf = [0u8; 4096];
    let t = Instant::now();
    while !done(&got) {
        assert!(
            t.elapsed() < Duration::from_secs(5),
            "timed out; got {got:?}"
        );
        match s.read(&mut buf) {
            Ok(0) => panic!("closed; got {got:?}"),
            Ok(n) => got.push_str(&String::from_utf8_lossy(&buf[..n])),
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut => {}
            Err(e) => panic!("{e}"),
        }
    }
    got
}

#[test]
fn the_event_stream_replays_from_since_and_then_follows() {
    let r = rig(None);
    for i in 0..3 {
        r.events.send(row(i)).unwrap();
    }
    until("the rows", || r.hub.state_json().contains("\"total\":3"));
    let mut s = TcpStream::connect(r.server.addr).unwrap();
    s.set_read_timeout(Some(Duration::from_millis(200)))
        .unwrap();
    s.write_all(b"GET /events?since=1 HTTP/1.1\r\nHost: x\r\n\r\n")
        .unwrap();
    let got = read_until(&mut s, |g| g.contains("id: 2\n"));
    assert!(got.starts_with("HTTP/1.1 200 OK"), "{got}");
    assert!(got.contains("text/event-stream"));
    assert!(
        got.contains("event: status\ndata: {"),
        "the status comes first: {got}"
    );
    assert!(got.contains("id: 1\n") && got.contains("K1AB"), "{got}");
    assert!(!got.contains("id: 0\n"), "since=1 skips row 0: {got}");
    // then a row that arrives after the subscription
    r.events.send(row(3)).unwrap();
    let more = read_until(&mut s, |g| g.contains("id: 3\n"));
    assert!(more.contains("K3AB"), "{more}");
    r.server.stop();
}

#[test]
fn a_bad_since_is_refused() {
    let r = rig(None);
    for q in ["since=x", "since=", "since=4294967296"] {
        let (code, _) = http(
            r.server.addr,
            &format!("GET /events?{q} HTTP/1.1\r\nHost: x\r\n\r\n"),
        );
        assert_eq!(code, 400, "{q}");
    }
    assert_eq!(
        http(r.server.addr, "GET /nope HTTP/1.1\r\nHost: x\r\n\r\n").0,
        404
    );
    r.server.stop();
}

/// Over the web only the two reads go without the account; with none configured nothing that changes anything is let in, however the header reads.
#[test]
fn commands_need_the_account() {
    let r = rig(Some(("u", "p")));
    let a = r.server.addr;
    assert_eq!(post(a, "status", None).0, 200, "a read");
    assert_eq!(post(a, "show", None).0, 200, "a read");
    for line in ["dial 7074000", "cq", "stop", "disarm", "target 4"] {
        assert_eq!(post(a, line, None).0, 401, "{line} without a header");
        assert_eq!(
            post(a, line, Some("u:wrong")).0,
            401,
            "{line} with a wrong password"
        );
    }
    assert_eq!(post(a, "cq", Some("u:p")), (200, "ok".to_string()));
    assert_eq!(
        post(a, "bad one", Some("u:p")),
        (400, "no such thing".to_string())
    );
    // a page from another site that the phone's browser attached the account to: refused whatever the credentials
    let cross = |origin: &str| {
        let body = "disarm";
        http(
            a,
            &format!(
                "POST /cmd HTTP/1.1\r\nHost: {a}\r\nOrigin: {origin}\r\nAuthorization: Basic {}\r\nContent-Length: {}\r\n\r\n{body}",
                b64("u:p"),
                body.len()
            ),
        )
        .0
    };
    assert_eq!(cross("http://evil.example"), 403);
    assert_eq!(
        cross(&format!("http://{a}")),
        200,
        "the page this server sent"
    );
    r.server.stop();

    let none = rig(None);
    assert_eq!(
        post(none.server.addr, "cq", Some("u:p")).0,
        401,
        "no account configured: nothing gets in"
    );
    assert_eq!(post(none.server.addr, "status", None).0, 200);
    none.server.stop();
}

/// The page: served at `/`, one file with nothing outside it (it must load from a summit with no network), and every command word it sends is one the machine's table knows,
/// the keying ones among them asking for the account. (The page's behaviour in a browser is `tests/browser/smoke.js`, by hand.)
#[test]
fn the_page_is_one_offline_file_and_sends_only_known_commands() {
    let r = rig(None);
    let (code, body) = http(r.server.addr, "GET / HTTP/1.1\r\nHost: x\r\n\r\n");
    assert_eq!(code, 200);
    assert!(body.len() < 64 * 1024, "{} bytes", body.len());
    for outside in [
        "http://",
        "https://",
        "src=\"//",
        "@import",
        "<link rel=\"stylesheet\"",
    ] {
        assert!(
            !body.contains(outside),
            "the page reaches outside itself: {outside}"
        );
    }
    for id in [
        "halt", "cq", "rows", "callgo", "loglist", "refset", "tgtset", "meset",
    ] {
        assert!(body.contains(&format!("id=\"{id}\"")), "{id}");
    }
    assert!(
        body.contains("EventSource") && body.contains("/state.json"),
        "push, with the poll as the way back"
    );
    // the command words the page sends, from the places it builds them
    for word in [
        "cq", "arm", "disarm", "stop", "call", "dial", "proto", "ref", "target", "me", "reset",
    ] {
        assert!(
            body.contains(&format!("'{word}")) || body.contains(&format!("'{word} ")),
            "the page does not send {word:?}"
        );
        let c = mfsk_app_shared_hosttest::web_ui::COMMANDS
            .iter()
            .find(|c| c.name == word);
        assert!(
            c.is_some_and(|c| !c.reads),
            "{word:?} is not a command the table knows"
        );
    }
    r.server.stop();
}
