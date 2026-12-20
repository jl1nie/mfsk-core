//! The board's web UI, as pure code: a bounded HTTP request parser, a fixed ring of the latest decodes, and the JSON / page the board answers with.
//!
//! Mode: design. A measurement piece (`docs/notes/PICO_WEB_UI_MEMORY.md`): what an HTTP front end costs a Pico 2 W whose RAM is full
//! (`embedded-poc/rp2350-wifi`: the heap arena's peak is 346-372 KB of 380, core 0's stack is the RAM's remainder, 30.5 KB of 32.5 used).
//!
//! `no_std`, **no `alloc`, no dependency**: every buffer is a fixed array the caller owns, and a response is written in pieces through
//! [`core::fmt::Write`] (a socket's writer), so there is no scratch buffer for a response. Nothing here opens a socket, reads a clock or
//! knows the radio: the firmware feeds [`Ring::push`] from its decode path and calls [`parse`] on what a socket read.
//! `hosttest/mfsk-app-shared` runs the tests; `embedded-poc/rp2350-qemu` measures the stack, heap and instructions on a Cortex-M33.
//!
//! **The page has no login; every command but the two that read (`show`, `status`: [`needs_account`]) does**, the ones that key the transmitter ([`is_keying`]) among
//! them. Such a request is let through only with an HTTP Basic header that
//! [`credentials_match`] accepts against the account the firmware already holds for the radio (`ICOM_USER` / `ICOM_PASS`: the owner's decision, 2026-12-07: the
//! IC-705's id and password). Otherwise the firmware answers 401 ([`write_head`] adds the challenge). HTTP is plain text: the account is readable by anyone on the LAN who
//! listens, and the radio's own login does not protect this page (the board is already logged in). An empty account never matches.

use core::fmt::{self, Write};

/// Decodes the ring holds (the newest first when listed).
pub const ROWS: usize = 24;
/// The longest FT8 / FT4 message text (37 characters, free text and hashed calls included, with room).
pub const MSG_MAX: usize = 37;
/// The request bytes the firmware keeps for one connection: the head and a command's body. More is [`Request::TooLarge`].
pub const REQ_MAX: usize = 512;
/// The longest command line a `POST /cmd` body may carry (`config.rs`'s lines are shorter).
pub const LINE_MAX: usize = 96;

/// One decode: the 15 / 7.5 s slot's UTC second of the day, SNR, DT in centiseconds, audio frequency, window or late path, the text.
#[derive(Clone, Copy)]
pub struct Row {
    pub utc_s: u32,
    pub snr: i8,
    pub dt_cs: i16,
    pub hz: u16,
    pub late: bool,
    len: u8,
    msg: [u8; MSG_MAX],
}

impl Row {
    pub const EMPTY: Row = Row {
        utc_s: 0,
        snr: 0,
        dt_cs: 0,
        hz: 0,
        late: false,
        len: 0,
        msg: [0; MSG_MAX],
    };

    /// The text is cut at [`MSG_MAX`] and anything that is not printable ASCII becomes `?` (a message is ASCII by construction).
    pub fn new(utc_s: u32, snr: i8, dt_cs: i16, hz: u16, late: bool, text: &str) -> Row {
        let mut r = Row {
            utc_s,
            snr,
            dt_cs,
            hz,
            late,
            ..Row::EMPTY
        };
        for b in text.bytes().take(MSG_MAX) {
            r.msg[r.len as usize] = if (0x20..0x7f).contains(&b) { b } else { b'?' };
            r.len += 1;
        }
        r
    }

    pub fn text(&self) -> &str {
        // only printable ASCII is ever stored
        core::str::from_utf8(&self.msg[..self.len as usize]).unwrap_or("")
    }
}

/// The latest [`ROWS`] decodes: a ring, the oldest overwritten. `Clone`: a firmware copies it under its lock (1.2 KB) and renders outside it.
#[derive(Clone)]
pub struct Ring {
    rows: [Row; ROWS],
    next: usize,
    total: u32,
}

impl Ring {
    pub const fn new() -> Ring {
        Ring {
            rows: [Row::EMPTY; ROWS],
            next: 0,
            total: 0,
        }
    }

    pub fn push(&mut self, r: Row) {
        self.rows[self.next] = r;
        self.next = (self.next + 1) % ROWS;
        self.total = self.total.wrapping_add(1);
    }

    /// Decodes pushed since the start (not the rows held).
    pub fn total(&self) -> u32 {
        self.total
    }

    pub fn len(&self) -> usize {
        (self.total as usize).min(ROWS)
    }

    pub fn is_empty(&self) -> bool {
        self.total == 0
    }

    /// The decode with the sequence number `seq` (the first ever pushed is 0, [`Ring::total`] - 1 is the newest), or `None` when it is not there: not pushed yet, or
    /// already overwritten. A reader that cannot hold the ring while it writes (a socket's pieces, with an `.await` between them) takes its rows by number from the
    /// `total` it saw at the start: a decode that lands meanwhile cannot repeat or reorder a row, it can only make an old one disappear.
    pub fn by_seq(&self, seq: u32) -> Option<Row> {
        let age = self.total.wrapping_sub(1).wrapping_sub(seq) as usize;
        if self.total == 0 || age >= self.len() {
            return None;
        }
        Some(self.rows[(self.next + ROWS - 1 - age) % ROWS])
    }

    /// The rows, newest first.
    pub fn newest_first(&self) -> impl Iterator<Item = &Row> {
        let n = self.len();
        (0..n).map(move |i| &self.rows[(self.next + ROWS - 1 - i) % ROWS])
    }
}

impl Default for Ring {
    fn default() -> Self {
        Ring::new()
    }
}

/// Which QSO machine owns the transmitter (`session.rs`: one at a time, by construction).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QsoRole {
    Off,
    /// The CQ side (`activator.rs`).
    Cq,
    /// The caller's side (`hunter.rs`).
    Call,
}

impl QsoRole {
    pub const fn as_str(self) -> &'static str {
        match self {
            QsoRole::Off => "off",
            QsoRole::Cq => "cq",
            QsoRole::Call => "call",
        }
    }
}

/// Where the machine stands. A fixed set, so the JSON piece that carries it has a known size.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QsoPhase {
    Idle,
    /// CQ out, nobody working.
    Cq,
    /// Called the target; nothing from them yet.
    Calling,
    /// A partner has answered.
    Working,
    /// The target number of contacts is reached.
    Done,
}

impl QsoPhase {
    pub const fn as_str(self) -> &'static str {
        match self {
            QsoPhase::Idle => "idle",
            QsoPhase::Cq => "cq",
            QsoPhase::Calling => "calling",
            QsoPhase::Working => "working",
            QsoPhase::Done => "done",
        }
    }
}

/// Whether the decoder's QSO-context a-priori rung (`ApContext`) is aimed at the partner. `Off` is the case the operator must be told about: there is a partner, but
/// `ApContext::new` returned `None` (a call that does not pack to 28 bits, `/R` beside `/P`, a token), so the rung that decodes the partner's reply below the blind
/// passes does not run for this QSO.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ApRung {
    /// No partner yet: nothing to aim at.
    #[default]
    Idle,
    /// The rung is aimed at the partner.
    On,
    /// A partner, and no rung: the QSO decodes without it.
    Off,
}

impl ApRung {
    pub const fn as_str(self) -> &'static str {
        match self {
            ApRung::Idle => "idle",
            ApRung::On => "on",
            ApRung::Off => "off",
        }
    }
}

/// The QSO part of the status: what the operator needs to see to trust (or stop) the transmitter.
pub struct QsoStatus<'a> {
    pub role: QsoRole,
    pub phase: QsoPhase,
    /// The call being worked, or "".
    pub partner: &'a str,
    /// The text decided for the next own slot, or "" (cut to [`MSG_MAX`] characters when written).
    pub next_tx: &'a str,
    /// Contacts logged in this activation, by either machine.
    pub logged: u16,
    /// Stop after this many; 0 = never.
    pub target: u16,
    /// Transmissions left before the board disarms itself; 0 = dry.
    pub armed_left: u16,
    /// The a-priori rung for the partner (see [`ApRung`]); set by the firmware, which builds the decoder's context.
    pub ap: ApRung,
}

impl QsoStatus<'static> {
    /// No machine running, nothing armed.
    pub const OFF: QsoStatus<'static> = QsoStatus {
        role: QsoRole::Off,
        phase: QsoPhase::Idle,
        partner: "",
        next_tx: "",
        logged: 0,
        target: 0,
        armed_left: 0,
        ap: ApRung::Idle,
    };
}

/// What the page shows besides the rows.
pub struct Status<'a> {
    pub utc_s: u32,
    pub dial_hz: u32,
    pub source: &'a str,
    pub proto: &'a str,
    pub slots: u32,
    pub dropped: u32,
    pub heap_kb: u32,
    pub armed: bool,
    pub qso: QsoStatus<'a>,
}

/// What a request asks for.
#[derive(Debug, PartialEq, Eq)]
pub enum Request<'a> {
    Index,
    State,
    /// `GET /events[?since=N]`: the rows from sequence number `N` on (`N` is the `total` the client last saw; none given: all the ring keeps), then every change, as they happen. A server that cannot hold a
    /// connection (the Pico's one socket) answers 404 and the client falls back to [`Request::State`].
    Events {
        since: u32,
    },
    /// `GET /logs` (the name is empty: the list of files) or `GET /logs/<name>`: a file of the log directory. The name is checked here: 1 to [`LOG_NAME_MAX`] bytes of
    /// letters, digits, `-`, `_` and `.`, and not starting with a `.`, so it cannot name a path. A server without a log directory answers 404.
    Log(&'a str),
    /// `POST /cmd`: one line for `config.rs`'s parser (trailing CR / LF removed).
    Command(&'a str),
    NotFound,
    BadRequest,
    /// The head or the body does not fit [`REQ_MAX`] / [`LINE_MAX`].
    TooLarge,
    /// Not all of it has arrived: read more and call again.
    Incomplete,
}

/// The longest file name `GET /logs/<name>` takes.
pub const LOG_NAME_MAX: usize = 64;

fn log_name_ok(n: &str) -> bool {
    !n.is_empty()
        && n.len() <= LOG_NAME_MAX
        && !n.starts_with('.')
        && n.bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.'))
}

fn find(h: &[u8], n: &[u8]) -> Option<usize> {
    h.windows(n.len()).position(|w| w == n)
}

fn starts_ci(h: &[u8], n: &[u8]) -> bool {
    h.len() >= n.len() && h[..n.len()].eq_ignore_ascii_case(n)
}

/// `since=N` in a query: `Some(0)` without one, `None` when `since` is not a `u32`. Other parameters are ignored.
fn since_of(query: Option<&[u8]>) -> Option<u32> {
    let Some(q) = query else { return Some(0) };
    for kv in q.split(|&b| b == b'&') {
        if let Some(v) = kv.strip_prefix(b"since=") {
            if v.is_empty() || v.len() > 10 || !v.iter().all(u8::is_ascii_digit) {
                return None;
            }
            let mut n: u64 = 0;
            for &c in v {
                n = n * 10 + (c - b'0') as u64;
            }
            return u32::try_from(n).ok();
        }
    }
    Some(0)
}

/// The request bytes a host server keeps for one connection. A browser's head is far bigger than [`REQ_MAX`] (measured on 2026-12-08: Chrome with the account attached got
/// `413`): the Pico's 512 B is what its page, a `fetch` of the same origin, was sized for and has not met a browser; a host has the room.
pub const HOST_REQ_MAX: usize = 8192;

/// [`parse_with`] at the firmware's [`REQ_MAX`].
pub fn parse(buf: &[u8]) -> Request<'_> {
    parse_with(buf, REQ_MAX)
}

/// Parses what a connection has read so far, keeping at most `req_max` bytes of head and body. No allocation; the returned command borrows `buf`.
pub fn parse_with(buf: &[u8], req_max: usize) -> Request<'_> {
    let Some(end) = find(buf, b"\r\n\r\n") else {
        return if buf.len() >= req_max {
            Request::TooLarge
        } else {
            Request::Incomplete
        };
    };
    let head = &buf[..end];
    let body = &buf[end + 4..];
    let line_end = find(head, b"\r\n").unwrap_or(head.len());
    let line = &head[..line_end];
    let mut it = line.split(|&b| b == b' ');
    let (Some(method), Some(path), Some(ver), None) = (it.next(), it.next(), it.next(), it.next())
    else {
        return Request::BadRequest;
    };
    if !ver.starts_with(b"HTTP/1.") {
        return Request::BadRequest;
    }
    // the query string is ignored, except `/events`'s `since`
    let mut pq = path.splitn(2, |&b| b == b'?');
    let path = pq.next().unwrap_or(path);
    let query = pq.next();
    match (method, path) {
        (b"GET", b"/") => Request::Index,
        (b"GET", b"/state.json") => Request::State,
        (b"GET", b"/logs") => Request::Log(""),
        (b"GET", p) if p.starts_with(b"/logs/") => {
            match core::str::from_utf8(&p[b"/logs/".len()..]) {
                Ok(n) if log_name_ok(n) => Request::Log(n),
                _ => Request::BadRequest,
            }
        }
        (b"GET", b"/events") => match since_of(query) {
            Some(since) => Request::Events { since },
            None => Request::BadRequest,
        },
        (b"POST", b"/cmd") => {
            let mut len: Option<usize> = None;
            let mut rest = &head[(line_end + 2).min(head.len())..];
            while !rest.is_empty() {
                let e = find(rest, b"\r\n").unwrap_or(rest.len());
                let h = &rest[..e];
                if starts_ci(h, b"content-length:") {
                    let v = &h[b"content-length:".len()..];
                    let mut n: usize = 0;
                    let mut any = false;
                    for &c in v.iter().filter(|c| **c != b' ') {
                        if !c.is_ascii_digit() {
                            return Request::BadRequest;
                        }
                        n = n.saturating_mul(10).saturating_add((c - b'0') as usize);
                        any = true;
                    }
                    if !any {
                        return Request::BadRequest;
                    }
                    len = Some(n);
                }
                rest = &rest[(e + 2).min(rest.len())..];
            }
            let Some(n) = len else {
                return Request::BadRequest;
            };
            if n > LINE_MAX || end + 4 + n > req_max {
                return Request::TooLarge;
            }
            if body.len() < n {
                return Request::Incomplete;
            }
            let Ok(s) = core::str::from_utf8(&body[..n]) else {
                return Request::BadRequest;
            };
            let s = s.trim_end_matches(['\r', '\n']);
            if s.is_empty() || s.bytes().any(|b| b < 0x20 || b == 0x7f) {
                return Request::BadRequest;
            }
            Request::Command(s)
        }
        (b"GET", _) | (b"POST", _) => Request::NotFound,
        _ => Request::BadRequest,
    }
}

/// One command line's first word, and what the web does with it.
pub struct Command {
    pub name: &'static str,
    /// Keys the transmitter or arms it.
    pub keying: bool,
    /// Only reads: let through without the account.
    pub reads: bool,
}

const fn cmd(name: &'static str, keying: bool, reads: bool) -> Command {
    Command {
        name,
        keying,
        reads,
    }
}

/// **Every command line a board accepts**, in one table: the QSO machines' (`session.rs`) and the settings' (`rp2350-wifi/src/config.rs`). [`is_keying`] and
/// [`needs_account`] read it, so a new command is classified where it is named; a host test fails when a word the parsers accept is not here.
pub const COMMANDS: &[Command] = &[
    cmd("show", false, true),
    cmd("status", false, true),
    // the QSO machines
    cmd("me", false, false),
    cmd("cq", true, false),
    cmd("call", true, false),
    cmd("stop", false, false),
    cmd("arm", true, false),
    cmd("disarm", false, false),
    cmd("txdf", false, false),
    cmd("sim", false, false),
    cmd("target", false, false),
    cmd("reset", false, false),
    // the settings
    cmd("ref", false, false),
    cmd("dial", false, false),
    cmd("mode", false, false),
    cmd("source", false, false),
    cmd("icom", false, false),
    cmd("spy", false, false),
    cmd("ft4cand", false, false),
    cmd("proto", false, false),
    cmd("qso", false, false),
    cmd("parity", false, false),
    cmd("blind", false, false),
    cmd("dump", false, false),
];

fn command_of(line: &str) -> Option<&'static Command> {
    let w = line.split_ascii_whitespace().next()?;
    COMMANDS.iter().find(|c| c.name == w)
}

/// A command that keys the transmitter or arms it (`call`, `cq`, `arm`). The web lets these through only with [`credentials_match`]. A word not in
/// [`COMMANDS`] is not keying (no parser accepts it).
pub fn is_keying(line: &str) -> bool {
    command_of(line).is_some_and(|c| c.keying)
}

/// The value of header `name` (lower case, with its colon) in the request head, trimmed, or `None`: absent, or the head is not complete.
fn header_value<'a>(buf: &'a [u8], name: &[u8]) -> Option<&'a [u8]> {
    let end = find(buf, b"\r\n\r\n")?;
    let head = &buf[..end];
    let mut rest = match find(head, b"\r\n") {
        Some(i) => &head[i + 2..],
        None => &[][..],
    };
    while !rest.is_empty() {
        let e = find(rest, b"\r\n").unwrap_or(rest.len());
        let h = &rest[..e];
        if starts_ci(h, name) {
            return Some(h[name.len()..].trim_ascii());
        }
        rest = rest.get(e + 2..).unwrap_or(&[]);
    }
    None
}

/// Is this request from the page this server sent (or from no browser)? A page from another site that the browser attached the account to names itself in `Origin`:
/// that is refused. No `Origin` (curl, a native client) passes; `Origin: http://<the Host header>` passes; anything else does not.
pub fn same_origin(buf: &[u8]) -> bool {
    let Some(origin) = header_value(buf, b"origin:") else {
        return true;
    };
    let Some(host) = header_value(buf, b"host:") else {
        return false;
    };
    starts_ci(origin, b"http://") && origin[b"http://".len()..].eq_ignore_ascii_case(host)
}

/// The text of an `Authorization: Basic <base64>` header in the request head (not decoded), or `None`: absent, another scheme, or the head is not complete.
pub fn basic_credentials(buf: &[u8]) -> Option<&[u8]> {
    let end = find(buf, b"\r\n\r\n")?;
    let head = &buf[..end];
    let mut rest = match find(head, b"\r\n") {
        Some(i) => &head[i + 2..],
        None => &[][..],
    };
    while !rest.is_empty() {
        let e = find(rest, b"\r\n").unwrap_or(rest.len());
        let h = &rest[..e];
        if starts_ci(h, b"authorization:") {
            let v = h[b"authorization:".len()..].trim_ascii();
            return if starts_ci(v, b"basic ") {
                Some(v[b"basic ".len()..].trim_ascii())
            } else {
                None
            };
        }
        rest = &rest[(e + 2).min(rest.len())..];
    }
    None
}

fn b64_val(c: u8) -> Option<u8> {
    match c {
        b'A'..=b'Z' => Some(c - b'A'),
        b'a'..=b'z' => Some(c - b'a' + 26),
        b'0'..=b'9' => Some(c - b'0' + 52),
        b'+' => Some(62),
        b'/' => Some(63),
        _ => None,
    }
}

/// Standard base64 (with or without `=` padding) into `out`; `None` for another character or when `out` is too small.
fn b64_decode(src: &[u8], out: &mut [u8]) -> Option<usize> {
    let body = match src {
        [b @ .., b'=', b'='] => b,
        [b @ .., b'='] => b,
        b => b,
    };
    let (mut n, mut acc, mut bits) = (0usize, 0u32, 0u32);
    for &c in body {
        acc = (acc << 6) | b64_val(c)? as u32;
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            *out.get_mut(n)? = (acc >> bits) as u8;
            n += 1;
            acc &= (1 << bits) - 1;
        }
    }
    Some(n)
}

/// Whether the base64 of a Basic header ([`basic_credentials`]) is `user:pass`. Compared without stopping at the first difference (the length is not hidden).
/// **An empty user or password never matches**: a build with no account set cannot be let in by an empty header.
pub fn credentials_match(b64: &[u8], user: &str, pass: &str) -> bool {
    if user.is_empty() || pass.is_empty() {
        return false;
    }
    let mut buf = [0u8; 96];
    let Some(n) = b64_decode(b64, &mut buf) else {
        return false;
    };
    let got = &buf[..n];
    let (u, p) = (user.as_bytes(), pass.as_bytes());
    if got.len() != u.len() + 1 + p.len() {
        return false;
    }
    let mut diff = 0u8;
    for (i, &g) in got.iter().enumerate() {
        let want = if i < u.len() {
            u[i]
        } else if i == u.len() {
            b':'
        } else {
            p[i - u.len() - 1]
        };
        diff |= g ^ want;
    }
    diff == 0
}

/// Whether a command line needs the account on the web: **every command except the two that only read** (`show`, `status`; a blank line is `show`), and a word
/// that is in no table too. [`is_keying`] is narrower (what keys the transmitter); the others still change what the board does: `dial` and `mode` move the radio,
/// `icom` and `source` point the board elsewhere, `me` is the callsign a later `cq` transmits, `stop` and `disarm` end a transmission.
pub fn needs_account(line: &str) -> bool {
    if line.split_ascii_whitespace().next().is_none() {
        return false;
    }
    !command_of(line).is_some_and(|c| c.reads)
}

/// The status line and headers. The body is closed by the connection (`Connection: close`, no length), so a JSON body is streamed with no buffer.
/// A 401 carries the Basic challenge, which makes a browser ask for the account.
pub fn write_head<W: Write>(
    out: &mut W,
    status: u16,
    ctype: &str,
    len: Option<usize>,
) -> fmt::Result {
    let reason = match status {
        200 => "OK",
        400 => "Bad Request",
        401 => "Unauthorized",
        403 => "Forbidden",
        404 => "Not Found",
        413 => "Payload Too Large",
        _ => "Error",
    };
    write!(
        out,
        "HTTP/1.1 {} {}\r\nContent-Type: {}\r\nCache-Control: no-store\r\nConnection: close\r\n",
        status, reason, ctype
    )?;
    if status == 401 {
        out.write_str("WWW-Authenticate: Basic realm=\"mfsk\"\r\n")?;
    }
    if let Some(n) = len {
        write!(out, "Content-Length: {}\r\n", n)?;
    }
    out.write_str("\r\n")
}

fn json_str<W: Write>(out: &mut W, s: &str) -> fmt::Result {
    out.write_char('"')?;
    for c in s.chars() {
        match c {
            '"' => out.write_str("\\\"")?,
            '\\' => out.write_str("\\\\")?,
            c if (c as u32) < 0x20 || c as u32 == 0x7f => write!(out, "\\u{:04x}", c as u32)?,
            c => out.write_char(c)?,
        }
    }
    out.write_char('"')
}

/// The longest piece [`state_head`], [`state_row`] or [`state_tail`] writes (a head with the largest numbers, a row of 37 characters that all need an escape, with
/// room): a firmware's staging buffer of this size never overflows. Pinned by a host test.
pub const PIECE_MAX: usize = 256;

/// The keys of `state.json`'s top level and of its `qso` object, in the order written. Pinned by a host test against the rendered JSON.
pub const STATE_FIELDS: &[&str] = &[
    "utc", "dial", "source", "proto", "slots", "dropped", "heap_kb", "armed", "total", "qso",
    "rows",
];
/// The keys of the `qso` object.
pub const QSO_FIELDS: &[&str] = &[
    "role",
    "phase",
    "partner",
    "logged",
    "target",
    "armed_left",
    "ap",
    "next",
];

/// `GET /state.json`, first piece: the status, up to `total` (which is [`Ring::total`] at the moment the rows were counted). The object stays open:
/// [`state_qso`], [`state_qso_next`] and [`state_rows_open`] follow.
pub fn state_head<W: Write>(out: &mut W, st: &Status<'_>, total: u32) -> fmt::Result {
    write!(
        out,
        "{{\"utc\":{},\"dial\":{},\"source\":",
        st.utc_s, st.dial_hz
    )?;
    json_str(out, st.source)?;
    out.write_str(",\"proto\":")?;
    json_str(out, st.proto)?;
    write!(
        out,
        ",\"slots\":{},\"dropped\":{},\"heap_kb\":{},\"armed\":{},\"total\":{}",
        st.slots, st.dropped, st.heap_kb, st.armed, total
    )
}

/// Second piece: the `qso` object's opening, up to `armed_left` (the partner's call is at most 13 characters, cut here).
pub fn state_qso<W: Write>(out: &mut W, q: &QsoStatus<'_>) -> fmt::Result {
    write!(
        out,
        ",\"qso\":{{\"role\":\"{}\",\"phase\":\"{}\",\"partner\":",
        q.role.as_str(),
        q.phase.as_str()
    )?;
    json_str(out, cut(q.partner, 13))?;
    write!(
        out,
        ",\"logged\":{},\"target\":{},\"armed_left\":{},\"ap\":\"{}\"",
        q.logged,
        q.target,
        q.armed_left,
        q.ap.as_str()
    )
}

/// Third piece: the text decided for the next own slot (at most [`MSG_MAX`] characters), the last key of the `qso` object, which it leaves open.
pub fn state_qso_next<W: Write>(out: &mut W, q: &QsoStatus<'_>) -> fmt::Result {
    out.write_str(",\"next\":")?;
    json_str(out, cut(q.next_tx, MSG_MAX))
}

/// Fourth piece: closes the `qso` object and opens the rows array.
pub fn state_rows_open<W: Write>(out: &mut W) -> fmt::Result {
    out.write_str("},\"rows\":[")
}

/// `s` cut to at most `n` characters, on a character boundary.
fn cut(s: &str, n: usize) -> &str {
    match s.char_indices().nth(n) {
        Some((i, _)) => &s[..i],
        None => s,
    }
}

/// One row of the array; `first` is true for the first row written (no comma before it).
pub fn state_row<W: Write>(out: &mut W, r: &Row, first: bool) -> fmt::Result {
    if !first {
        out.write_char(',')?;
    }
    write!(
        out,
        "{{\"t\":{},\"snr\":{},\"dt\":{},\"hz\":{},\"late\":{},\"m\":",
        r.utc_s, r.snr, r.dt_cs, r.hz, r.late
    )?;
    json_str(out, r.text())?;
    out.write_char('}')
}

/// The last piece.
pub fn state_tail<W: Write>(out: &mut W) -> fmt::Result {
    out.write_str("]}")
}

/// `GET /state.json` whole: the status and the rows, newest first (the pieces in order). The writer may be a socket; a firmware with no room for the whole
/// answer writes the pieces itself, one at a time, taking each row from the ring by [`Ring::by_seq`].
pub fn render_state<W: Write>(out: &mut W, st: &Status<'_>, ring: &Ring) -> fmt::Result {
    state_head(out, st, ring.total())?;
    state_qso(out, &st.qso)?;
    state_qso_next(out, &st.qso)?;
    state_rows_open(out)?;
    for (i, r) in ring.newest_first().enumerate() {
        state_row(out, r, i == 0)?;
    }
    state_tail(out)
}

/// The page: in flash, served as it is. It polls `/state.json` every 2 s and posts a settings line to `/cmd`.
pub const INDEX_HTML: &str = "<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width,initial-scale=1'>\
<title>mfsk</title><style>body{font:14px monospace;margin:8px}td{padding:0 6px}.l{color:#888}</style>\
<div id=s></div><table id=t></table>\
<form onsubmit='return c(this)'><input name=l size=40 placeholder='dial 7074000'><button>send</button></form><pre id=r></pre>\
<script>\
function f(){fetch('/state.json').then(r=>r.json()).then(j=>{\
s.textContent=j.source+' '+j.proto+' '+j.dial+' Hz  slots '+j.slots+'  dropped '+j.dropped+'  heap '+j.heap_kb+' KB';\
t.innerHTML=j.rows.map(x=>'<tr'+(x.late?' class=l':'')+'><td>'+x.t+'<td>'+x.snr+'<td>'+(x.dt/100).toFixed(2)+'<td>'+x.hz+'<td>'+\
x.m.replace(/[<>&]/g,'?')).join('')}).catch(e=>{})}\
function c(e){fetch('/cmd',{method:'POST',body:e.l.value}).then(r=>r.text()).then(x=>r.textContent=x);return false}\
f();setInterval(f,2000)</script>";
