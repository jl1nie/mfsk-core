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
