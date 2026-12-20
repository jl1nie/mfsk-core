//! `web_ui`: the request parser's edges, the ring's order, and that the page's JSON is JSON.
use mfsk_app_shared_hosttest::web_ui::*;

fn st<'a>() -> Status<'a> {
    Status {
        utc_s: 45_000,
        dial_hz: 7_074_000,
        source: "icom",
        proto: "ft8",
        slots: 12,
        dropped: 1,
        heap_kb: 340,
        armed: false,
        qso: QsoStatus::OFF,
    }
}

fn render(ring: &Ring, st: &Status) -> String {
    let mut s = String::new();
    render_state(&mut s, st, ring).unwrap();
    s
}

#[test]
fn get_routes() {
    assert_eq!(parse(b"GET / HTTP/1.1\r\nHost: x\r\n\r\n"), Request::Index);
    assert_eq!(parse(b"GET /state.json HTTP/1.1\r\n\r\n"), Request::State);
    assert_eq!(
        parse(b"GET /state.json?x=1 HTTP/1.0\r\n\r\n"),
        Request::State
    );
    assert_eq!(parse(b"GET /nope HTTP/1.1\r\n\r\n"), Request::NotFound);
    assert_eq!(parse(b"DELETE / HTTP/1.1\r\n\r\n"), Request::BadRequest);
    assert_eq!(parse(b"GET / SPDY/3\r\n\r\n"), Request::BadRequest);
    assert_eq!(parse(b"GET /\r\n\r\n"), Request::BadRequest);
    assert_eq!(parse(b"GET / HTTP/1.1 extra\r\n\r\n"), Request::BadRequest);
}

#[test]
fn an_unfinished_head_waits_and_a_huge_one_is_refused() {
    assert_eq!(parse(b"GET / HTTP/1.1\r\nHost: x"), Request::Incomplete);
    assert_eq!(parse(b""), Request::Incomplete);
    let big = vec![b'a'; REQ_MAX];
    assert_eq!(parse(&big), Request::TooLarge);
}

#[test]
fn post_cmd() {
    let ok = b"POST /cmd HTTP/1.1\r\nContent-Length: 15\r\n\r\ndial 7074000\r\n\n";
    // 15 bytes of body: "dial 7074000\r\n\n" -> trailing CR / LF removed
    assert_eq!(parse(ok), Request::Command("dial 7074000"));
    // header name in any case, spaces around the value
    assert_eq!(
        parse(b"POST /cmd HTTP/1.1\r\ncontent-length:  4\r\n\r\nshow"),
        Request::Command("show")
    );
    // the body has not all arrived
    assert_eq!(
        parse(b"POST /cmd HTTP/1.1\r\nContent-Length: 10\r\n\r\nshow"),
        Request::Incomplete
    );
    // no length, a bad length, an empty body, a control byte
    assert_eq!(
        parse(b"POST /cmd HTTP/1.1\r\n\r\nshow"),
        Request::BadRequest
    );
    assert_eq!(
        parse(b"POST /cmd HTTP/1.1\r\nContent-Length: 4x\r\n\r\nshow"),
        Request::BadRequest
    );
    assert_eq!(
        parse(b"POST /cmd HTTP/1.1\r\nContent-Length: 0\r\n\r\n"),
        Request::BadRequest
    );
    assert_eq!(
        parse(b"POST /cmd HTTP/1.1\r\nContent-Length: 4\r\n\r\nsh\x01w"),
        Request::BadRequest
    );
    // too long a line, and a length that overflows the usize
    let long = format!(
        "POST /cmd HTTP/1.1\r\nContent-Length: {}\r\n\r\n{}",
        LINE_MAX + 1,
        "a".repeat(LINE_MAX + 1)
    );
    assert_eq!(parse(long.as_bytes()), Request::TooLarge);
    assert_eq!(
        parse(b"POST /cmd HTTP/1.1\r\nContent-Length: 99999999999999999999999\r\n\r\n"),
        Request::TooLarge
    );
    // GET /cmd is not a command
    assert_eq!(parse(b"GET /cmd HTTP/1.1\r\n\r\n"), Request::NotFound);
}

#[test]
fn the_parser_never_panics_on_any_prefix_of_any_request() {
    let reqs: [&[u8]; 3] = [
        b"POST /cmd HTTP/1.1\r\nHost: a\r\ncontent-length: 12\r\n\r\ndial 7074000",
        b"GET /state.json HTTP/1.1\r\nAccept: */*\r\n\r\n",
        b"\xff\xfe POST /cmd \r\n\r\n\r\n",
    ];
    for r in reqs {
        for n in 0..=r.len() {
            let _ = parse(&r[..n]);
        }
    }
    // every byte value in a short head
    for b in 0..=255u8 {
        let _ = parse(&[
            b, b' ', b'/', b' ', b'H', b'T', b'T', b'P', b'/', b'1', b'\r', b'\n', b'\r', b'\n',
        ]);
    }
}

#[test]
fn keying_commands_are_named() {
    for l in ["call JA1ABC", "cq", "arm", "  arm now"] {
        assert!(is_keying(l), "{l}");
    }
    for l in [
        "dial 7074000",
        "show",
        "qso off",
        "proto ft4",
        "",
        "calls",
        "carm",
    ] {
        assert!(!is_keying(l), "{l}");
    }
}

#[test]
fn the_ring_lists_newest_first_and_wraps() {
    let mut r = Ring::new();
    assert!(r.is_empty());
    assert_eq!(r.newest_first().count(), 0);
    for i in 0..(ROWS as u32 + 5) {
        r.push(Row::new(i, -10, 5, 1500, false, &format!("CQ T{i}")));
    }
    assert_eq!(r.total(), ROWS as u32 + 5);
    assert_eq!(r.len(), ROWS);
    let t: Vec<u32> = r.newest_first().map(|x| x.utc_s).collect();
    assert_eq!(t.first(), Some(&(ROWS as u32 + 4)));
    assert_eq!(t.last(), Some(&5));
    assert!(t.windows(2).all(|w| w[0] == w[1] + 1));
}

#[test]
fn a_row_is_cut_and_made_printable() {
    let long = "A".repeat(80);
    assert_eq!(Row::new(0, 0, 0, 0, false, &long).text().len(), MSG_MAX);
    // "é" is two UTF-8 bytes, "\n" one: each stored byte that is not printable ASCII becomes '?'
    assert_eq!(
        Row::new(0, 0, 0, 0, false, "CQ \u{e9}\n\"X\"").text(),
        "CQ ???\"X\""
    );
}

#[test]
fn the_json_parses_and_carries_the_rows() {
    let mut r = Ring::new();
    let j = render(&r, &st());
    let v: serde_json::Value = serde_json::from_str(&j).unwrap();
    assert_eq!(v["rows"].as_array().unwrap().len(), 0);
    assert_eq!(v["dial"], 7_074_000);
    assert_eq!(v["armed"], false);

    r.push(Row::new(100, -12, -35, 1234, false, "CQ JA1ABC PM95"));
    r.push(Row::new(115, 3, 12, 2100, true, "JA1ABC 7K1XYZ -05"));
    let v: serde_json::Value = serde_json::from_str(&render(&r, &st())).unwrap();
    let rows = v["rows"].as_array().unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[0]["m"], "JA1ABC 7K1XYZ -05");
    assert_eq!(rows[0]["late"], true);
    assert_eq!(rows[1]["snr"], -12);
    assert_eq!(rows[1]["dt"], -35);
    assert_eq!(v["total"], 2);
}

#[test]
fn quotes_backslashes_and_controls_in_text_cannot_break_the_json() {
    let mut r = Ring::new();
    r.push(Row::new(1, 0, 0, 0, false, "A\"B\\C"));
    let s = Status {
        source: "we\"ird\\\n",
        proto: "\u{1}",
        ..st()
    };
    let v: serde_json::Value = serde_json::from_str(&render(&r, &s)).unwrap();
    assert_eq!(v["rows"][0]["m"], "A\"B\\C");
    assert_eq!(v["source"], "we\"ird\\\n");
    assert_eq!(v["proto"], "\u{1}");
}

#[test]
fn a_full_ring_of_longest_messages_fits_the_response_budget() {
    let mut r = Ring::new();
    for i in 0..ROWS {
        r.push(Row::new(
            86_399,
            -24,
            -250,
            4_999,
            true,
            &"W".repeat(MSG_MAX + i),
        ));
    }
    let n = render(&r, &st()).len();
    // the number the firmware's chunked writer is sized against: stated, not assumed
    assert!(n < 3_000, "worst-case /state.json is {n} B");
}

#[test]
fn the_head_and_the_page() {
    let mut s = String::new();
    write_head(&mut s, 200, "text/html", Some(INDEX_HTML.len())).unwrap();
    assert!(s.starts_with("HTTP/1.1 200 OK\r\n"));
    assert!(s.ends_with("\r\n\r\n"));
    assert!(s.contains(&format!("Content-Length: {}\r\n", INDEX_HTML.len())));
    let mut s = String::new();
    write_head(&mut s, 413, "text/plain", None).unwrap();
    assert!(s.contains("413 Payload Too Large") && !s.contains("Content-Length"));
    assert!(
        INDEX_HTML.len() < 2_048,
        "the page is {} B",
        INDEX_HTML.len()
    );
    assert!(INDEX_HTML.is_ascii());
}

// ---- the Basic account (the IC-705's, for the commands that key the transmitter) ----

/// `base64("user:pass")` is the textbook vector; the others are RFC 7617's `Aladdin:open sesame`.
#[test]
fn basic_credentials_are_read_and_matched() {
    let req = b"POST /cmd HTTP/1.1\r\nHost: x\r\nauthorization:  Basic dXNlcjpwYXNz \r\nContent-Length: 2\r\n\r\ncq";
    let b64 = basic_credentials(req).expect("header");
    assert_eq!(b64, b"dXNlcjpwYXNz");
    assert!(credentials_match(b64, "user", "pass"));
    assert!(credentials_match(
        b"QWxhZGRpbjpvcGVuIHNlc2FtZQ==",
        "Aladdin",
        "open sesame"
    ));
    // the padding may be left out
    assert!(credentials_match(
        b"QWxhZGRpbjpvcGVuIHNlc2FtZQ",
        "Aladdin",
        "open sesame"
    ));
}

#[test]
fn wrong_credentials_do_not_match() {
    let b64 = b"dXNlcjpwYXNz"; // user:pass
    assert!(!credentials_match(b64, "user", "pasS")); // one character
    assert!(!credentials_match(b64, "user", "passs")); // longer
    assert!(!credentials_match(b64, "user", "pas")); // shorter
    assert!(!credentials_match(b64, "usex", "pass"));
    assert!(!credentials_match(b64, "user:pas", "s")); // the same bytes split elsewhere is the same string: but not a match for a different pair
    assert!(!credentials_match(b"dXNlcjpwYXNz!", "user", "pass")); // not base64
    assert!(!credentials_match(b"", "user", "pass"));
}

/// A build with no account (`ICOM_USER` / `ICOM_PASS` empty) must not be opened by an empty or a bare-colon header.
#[test]
fn an_empty_account_never_matches() {
    assert!(!credentials_match(b"Og==", "", "")); // ":"
    assert!(!credentials_match(b"", "", ""));
    assert!(!credentials_match(b"dXNlcjo=", "user", "")); // "user:"
    assert!(!credentials_match(b"OnBhc3M=", "", "pass")); // ":pass"
}

#[test]
fn other_authorization_forms_give_nothing() {
    assert_eq!(basic_credentials(b"GET / HTTP/1.1\r\n\r\n"), None);
    let bearer = b"GET / HTTP/1.1\r\nAuthorization: Bearer abc\r\n\r\n";
    assert_eq!(basic_credentials(bearer), None);
    // the head is not complete: nothing yet
    assert_eq!(
        basic_credentials(b"GET / HTTP/1.1\r\nAuthorization: Basic QQ=="),
        None
    );
    // not read from the body
    let in_body =
        b"POST /cmd HTTP/1.1\r\nContent-Length: 30\r\n\r\nAuthorization: Basic dXNlcjpwYXNz";
    assert_eq!(basic_credentials(in_body), None);
}

/// Whatever a client sends, the three functions neither panic nor match: every prefix of a good request and a run of arbitrary bytes.
#[test]
fn the_account_code_does_not_panic() {
    let good =
        b"POST /cmd HTTP/1.1\r\nAuthorization: Basic dXNlcjpwYXNz\r\nContent-Length: 2\r\n\r\ncq";
    for n in 0..=good.len() {
        let _ = basic_credentials(&good[..n]);
    }
    let mut x: u32 = 0x1234_5678;
    for len in 0..200usize {
        let mut v = [0u8; 200];
        for b in v.iter_mut().take(len) {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            *b = (x >> 24) as u8;
        }
        let _ = basic_credentials(&v[..len]);
        assert!(!credentials_match(&v[..len], "user", "pass"));
    }
    // longer than the decode buffer: refused, not cut
    let long = [b'A'; 400];
    assert!(!credentials_match(&long, "user", "pass"));
}

#[test]
fn a_401_carries_the_challenge() {
    let mut s = String::new();
    write_head(&mut s, 401, "text/plain", Some(0)).unwrap();
    assert!(s.starts_with("HTTP/1.1 401 Unauthorized\r\n"), "{s}");
    assert!(
        s.contains("WWW-Authenticate: Basic realm=\"mfsk\"\r\n"),
        "{s}"
    );
    assert!(s.ends_with("\r\n\r\n"));
    // and only a 401 does
    let mut ok = String::new();
    write_head(&mut ok, 200, "text/plain", None).unwrap();
    assert!(!ok.contains("WWW-Authenticate"));
}

/// Over the web only the two commands that read go without the account: anything else changes what the board does (the radio's dial, its address, the callsign a `cq` sends).
#[test]
fn only_the_reads_go_without_the_account() {
    for line in ["show", "status", "  show  ", "status now", ""] {
        assert!(!needs_account(line), "{line:?}");
    }
    for line in [
        "dial 7074000",
        "mode usb-d",
        "icom 192.168.1.5",
        "source icom",
        "spy 1.2.3.4:5555",
        "proto ft4",
        "me JL1NIE PM95",
        "txdf 1500",
        "sim on",
        "stop",
        "disarm",
        "cq",
        "call JA1XYZ",
        "arm 2",
        "SHOW", // the parsers are case-sensitive: not a read
        "shown",
        "show;dial 7074000",
    ] {
        assert!(needs_account(line), "{line:?}");
    }
    // whatever the account gate is, a keying command always needs it
    for line in ["cq", "call X", "arm"] {
        assert!(is_keying(line) && needs_account(line));
    }
}

// ---- the answer in pieces (a firmware with no room for the whole of it) ----

fn pieces(ring: &Ring, st: &Status) -> (String, usize) {
    let mut s = String::new();
    let mut longest = 0;
    let mut one = |f: &dyn Fn(&mut String) -> std::fmt::Result| {
        let mut p = String::new();
        f(&mut p).unwrap();
        longest = longest.max(p.len());
        s.push_str(&p);
    };
    let total = ring.total();
    one(&|p| state_head(p, st, total));
    one(&|p| state_qso(p, &st.qso));
    one(&|p| state_qso_next(p, &st.qso));
    one(&|p| state_rows_open(p));
    // the way a firmware does it: by sequence number, from the total it saw
    let mut first = true;
    for age in 0..total.min(ROWS as u32) {
        if let Some(r) = ring.by_seq(total - 1 - age) {
            one(&|p| state_row(p, &r, first));
            first = false;
        }
    }
    one(&|p| state_tail(p));
    (s, longest)
}

/// The pieces, taken by sequence number, are the same bytes as `render_state`, for an empty ring, a part-filled one, a full one and a wrapped one.
#[test]
fn the_pieces_are_the_whole_answer() {
    for n in [0usize, 1, 2, ROWS - 1, ROWS, ROWS + 1, 3 * ROWS + 5] {
        let mut ring = Ring::new();
        for i in 0..n {
            ring.push(Row::new(
                i as u32,
                -(i as i8 % 30),
                i as i16,
                1000 + i as u16,
                i % 3 == 0,
                &format!("CQ K{i} FN42"),
            ));
        }
        let (whole, _) = (render(&ring, &st()), 0);
        let (parts, _) = pieces(&ring, &st());
        assert_eq!(parts, whole, "{n} rows");
    }
}

/// Whatever the numbers and the text, no piece is longer than `PIECE_MAX`: the firmware's staging buffer cannot overflow (an overflow would cut the JSON).
#[test]
fn no_piece_is_longer_than_the_staging_buffer() {
    let mut ring = Ring::new();
    // every message character an escape: the worst case for a row
    let worst = "\"\\".repeat(MSG_MAX);
    for _ in 0..ROWS {
        ring.push(Row::new(
            u32::MAX,
            i8::MIN,
            i16::MIN,
            u16::MAX,
            true,
            &worst,
        ));
    }
    let big = Status {
        utc_s: u32::MAX,
        dial_hz: u32::MAX,
        source: "icom",
        proto: "ft8",
        slots: u32::MAX,
        dropped: u32::MAX,
        heap_kb: u32::MAX,
        armed: true,
        qso: QsoStatus {
            role: QsoRole::Call,
            phase: QsoPhase::Working,
            // every character an escape, and longer than a call or a message can be: both are cut
            partner: &"\"\\".repeat(10),
            next_tx: &"\"\\".repeat(MSG_MAX),
            logged: u16::MAX,
            target: u16::MAX,
            armed_left: u16::MAX,
            ap: mfsk_app_shared_hosttest::web_ui::ApRung::Idle,
        },
    };
    let (_, longest) = pieces(&ring, &big);
    assert!(longest <= PIECE_MAX, "{longest} > {PIECE_MAX}");
    // and the bound is not vacuous: the worst row is more than half of it
    assert!(longest > PIECE_MAX / 2, "{longest}");
}

/// A decode that lands while the pieces are being written cannot repeat or reorder a row: the rows are taken by the number they had when the total was read.
#[test]
fn a_decode_during_the_answer_cannot_repeat_a_row() {
    let mut ring = Ring::new();
    for i in 0..10u32 {
        ring.push(Row::new(i, 0, 0, 1000 + i as u16, false, &format!("M{i}")));
    }
    let total0 = ring.total();
    let mut seen = Vec::new();
    for age in 0..total0 {
        if age == 3 {
            // three more decodes arrive halfway through
            for j in 100..103u32 {
                ring.push(Row::new(j, 0, 0, 0, false, "NEW"));
            }
        }
        if let Some(r) = ring.by_seq(total0 - 1 - age) {
            seen.push(r.utc_s);
        }
    }
    assert_eq!(
        seen,
        [9, 8, 7, 6, 5, 4, 3, 2, 1, 0],
        "newest first, none twice, none new"
    );
    // a row that has been overwritten is gone, not replaced by another
    let mut small = Ring::new();
    for i in 0..(ROWS as u32 + 2) {
        small.push(Row::new(i, 0, 0, 0, false, "X"));
    }
    assert!(small.by_seq(0).is_none() && small.by_seq(1).is_none());
    assert_eq!(small.by_seq(2).map(|r| r.utc_s), Some(2));
    assert!(small.by_seq(ROWS as u32 + 2).is_none(), "not pushed yet");
    assert!(Ring::new().by_seq(0).is_none());
}

// ---- the contract: the keys, the events request, the command table ----

/// The object's keys, sorted (serde_json's map does not keep the order written).
fn keys(v: &serde_json::Value) -> Vec<String> {
    let mut k: Vec<String> = v.as_object().unwrap().keys().cloned().collect();
    k.sort();
    k
}

fn sorted(t: &[&str]) -> Vec<String> {
    let mut k: Vec<String> = t.iter().map(|s| s.to_string()).collect();
    k.sort();
    k
}

/// `STATE_FIELDS` and `QSO_FIELDS` are what `state.json` carries, no more and no fewer, in the order written (a client written from the table sees the same keys).
#[test]
fn state_json_keys_match_the_table() {
    let q = QsoStatus {
        role: QsoRole::Cq,
        phase: QsoPhase::Working,
        partner: "W1AW",
        next_tx: "W1AW JL1NIE/P -07",
        logged: 2,
        target: 10,
        armed_left: 5,
        ap: mfsk_app_shared_hosttest::web_ui::ApRung::Off,
    };
    let s = Status { qso: q, ..st() };
    let text = render(&Ring::new(), &s);
    let v: serde_json::Value = serde_json::from_str(&text).unwrap();
    assert_eq!(keys(&v), sorted(STATE_FIELDS));
    assert_eq!(keys(&v["qso"]), sorted(QSO_FIELDS));
    // and written in the table's order
    for table in [STATE_FIELDS, QSO_FIELDS] {
        let at: Vec<usize> = table
            .iter()
            .map(|k| text.find(&format!("\"{k}\":")).unwrap())
            .collect();
        assert!(at.windows(2).all(|w| w[0] < w[1]), "{table:?} at {at:?}");
    }
    assert_eq!(v["qso"]["role"], "cq");
    assert_eq!(v["qso"]["phase"], "working");
    assert_eq!(v["qso"]["partner"], "W1AW");
    assert_eq!(v["qso"]["next"], "W1AW JL1NIE/P -07");
    assert_eq!(v["qso"]["logged"], 2);
    assert_eq!(v["qso"]["target"], 10);
    assert_eq!(v["qso"]["armed_left"], 5);
    assert_eq!(v["qso"]["ap"], "off");
}

/// A call or a message longer than its field is cut, never overflowing a piece.
#[test]
fn the_qso_texts_are_cut_to_their_fields() {
    let q = QsoStatus {
        partner: "ABCDEFGHIJKLMNOPQRSTUVWXYZ",
        next_tx: &"X".repeat(100),
        ..QsoStatus::OFF
    };
    let s = Status { qso: q, ..st() };
    let v: serde_json::Value = serde_json::from_str(&render(&Ring::new(), &s)).unwrap();
    assert_eq!(v["qso"]["partner"].as_str().unwrap().len(), 13);
    assert_eq!(v["qso"]["next"].as_str().unwrap().len(), MSG_MAX);
}

fn get(path: &str) -> Vec<u8> {
    format!("GET {path} HTTP/1.1\r\nHost: x\r\n\r\n").into_bytes()
}

#[test]
fn the_events_request_reads_since() {
    assert_eq!(parse(&get("/events")), Request::Events { since: 0 });
    assert_eq!(parse(&get("/events?since=0")), Request::Events { since: 0 });
    assert_eq!(
        parse(&get("/events?since=41")),
        Request::Events { since: 41 }
    );
    assert_eq!(
        parse(&get("/events?x=1&since=7")),
        Request::Events { since: 7 }
    );
    assert_eq!(
        parse(&get("/events?since=4294967295")),
        Request::Events { since: u32::MAX }
    );
    // not a number, nothing, or past a u32: refused, not read as 0 (which would replay the whole ring)
    for bad in [
        "/events?since=",
        "/events?since=-1",
        "/events?since=abc",
        "/events?since=4294967296",
        "/events?since=99999999999999999999",
        "/events?since=1x",
    ] {
        assert_eq!(parse(&get(bad)), Request::BadRequest, "{bad}");
    }
    // the state page still ignores a query
    assert_eq!(parse(&get("/state.json?since=5")), Request::State);
}

/// The table is shaped as the gates assume: unique words, the two reads, and exactly `cq` / `call` / `arm` keying.
#[test]
fn the_command_table_is_shaped_as_the_gates_assume() {
    let mut names: Vec<_> = COMMANDS.iter().map(|c| c.name).collect();
    names.sort();
    let n = names.len();
    names.dedup();
    assert_eq!(names.len(), n, "a word is in the table twice");
    let mut reads: Vec<_> = COMMANDS
        .iter()
        .filter(|c| c.reads)
        .map(|c| c.name)
        .collect();
    reads.sort();
    assert_eq!(reads, ["show", "status"]);
    let mut keying: Vec<_> = COMMANDS
        .iter()
        .filter(|c| c.keying)
        .map(|c| c.name)
        .collect();
    keying.sort();
    assert_eq!(keying, ["arm", "call", "cq"]);
    assert!(COMMANDS.iter().all(|c| !(c.keying && c.reads)));
}

/// A command from another site's page is not the operator's, whatever account the browser attached.
#[test]
fn only_the_pages_own_origin_passes() {
    let req =
        |h: &str| format!("POST /cmd HTTP/1.1\r\n{h}Content-Length: 3\r\n\r\ncq ").into_bytes();
    assert!(
        same_origin(&req("Host: 192.168.4.1\r\n")),
        "no Origin: curl, a native client"
    );
    assert!(same_origin(&req(
        "Host: 192.168.4.1\r\nOrigin: http://192.168.4.1\r\n"
    )));
    assert!(same_origin(&req(
        "host: 192.168.4.1:8080\r\norigin: HTTP://192.168.4.1:8080\r\n"
    )));
    assert!(!same_origin(&req(
        "Host: 192.168.4.1\r\nOrigin: http://evil.example\r\n"
    )));
    assert!(
        !same_origin(&req("Host: 192.168.4.1\r\nOrigin: https://192.168.4.1\r\n")),
        "another scheme is another origin"
    );
    assert!(
        !same_origin(&req("Host: 192.168.4.1\r\nOrigin: null\r\n")),
        "a sandboxed or redirected page says null"
    );
    assert!(
        !same_origin(&req("Origin: http://192.168.4.1\r\n")),
        "an Origin and no Host to match it"
    );
    assert!(!same_origin(&req(
        "Host: 192.168.4.1\r\nOrigin: http://192.168.4.1.evil.example\r\n"
    )));
}

#[test]
fn the_log_paths_name_files_and_nothing_else() {
    let r = |p: &str| {
        let b = format!("GET {p} HTTP/1.1\r\nHost: x\r\n\r\n").into_bytes();
        match parse(&b) {
            Request::Log(n) => Some(n.to_string()),
            _ => None,
        }
    };
    assert_eq!(r("/logs").as_deref(), Some(""));
    assert_eq!(
        r("/logs/ALL-20261208.TXT").as_deref(),
        Some("ALL-20261208.TXT")
    );
    assert_eq!(
        r("/logs/activation-20261208-0412-JL1NIE.adi").as_deref(),
        Some("activation-20261208-0412-JL1NIE.adi")
    );
    for bad in [
        "/logs/",
        "/logs/..",
        "/logs/.env",
        "/logs/../x",
        "/logs/a/b",
        "/logs/a%2fb",
        "/logs/a b",
        &format!("/logs/{}", "x".repeat(LOG_NAME_MAX + 1)),
    ] {
        assert!(r(bad).is_none(), "{bad}");
    }
}

/// A browser's request head is long (user agent, client hints, accept lists, the account): the firmware's 512 B does not hold it, a host's buffer does. Chrome with the account
/// attached was refused `413` by a host server sized like the Pico's (2026-12-08); the host limit is still a bound.
#[test]
fn a_browsers_head_fits_the_host_limit_and_not_the_firmwares() {
    let head = "GET /state.json HTTP/1.1\r\nHost: 192.168.4.1:8080\r\nConnection: keep-alive\r\n\
sec-ch-ua: \"Chromium\";v=\"140\", \"Not=A?Brand\";v=\"24\", \"Google Chrome\";v=\"140\"\r\nsec-ch-ua-mobile: ?1\r\nsec-ch-ua-platform: \"Android\"\r\n\
Authorization: Basic dTpwYXNzd29yZHBhc3N3b3JkcGFzc3dvcmQ=\r\nUser-Agent: Mozilla/5.0 (Linux; Android 14; Pixel 8) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/140.0.0.0 Mobile Safari/537.36\r\n\
Accept: text/html,application/xhtml+xml,application/xml;q=0.9,image/avif,image/webp,image/apng,*/*;q=0.8,application/signed-exchange;v=b3;q=0.7\r\n\
Sec-Fetch-Site: none\r\nSec-Fetch-Mode: navigate\r\nSec-Fetch-User: ?1\r\nSec-Fetch-Dest: document\r\nAccept-Encoding: gzip, deflate\r\nAccept-Language: ja,en-US;q=0.9,en;q=0.8\r\n\r\n";
    let b = head.as_bytes();
    assert!(b.len() > REQ_MAX && b.len() < 1500, "{} bytes", b.len());
    assert!(matches!(parse(&b[..REQ_MAX]), Request::TooLarge));
    assert!(matches!(parse_with(b, HOST_REQ_MAX), Request::State));
    // still a bound: no end of head within the limit is TooLarge, however it is read
    let endless = vec![b'a'; HOST_REQ_MAX];
    assert!(matches!(
        parse_with(&endless, HOST_REQ_MAX),
        Request::TooLarge
    ));
}
