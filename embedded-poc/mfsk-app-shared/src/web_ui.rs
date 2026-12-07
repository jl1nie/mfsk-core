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
//! **No authentication.** A request that keys the transmitter ([`is_keying`]) is for the firmware to refuse or to gate on a token it holds.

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

/// The latest [`ROWS`] decodes: a ring, the oldest overwritten.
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
}

/// What a request asks for.
#[derive(Debug, PartialEq, Eq)]
pub enum Request<'a> {
    Index,
    State,
    /// `POST /cmd`: one line for `config.rs`'s parser (trailing CR / LF removed).
    Command(&'a str),
    NotFound,
    BadRequest,
    /// The head or the body does not fit [`REQ_MAX`] / [`LINE_MAX`].
    TooLarge,
    /// Not all of it has arrived: read more and call again.
    Incomplete,
}

fn find(h: &[u8], n: &[u8]) -> Option<usize> {
    h.windows(n.len()).position(|w| w == n)
}

fn starts_ci(h: &[u8], n: &[u8]) -> bool {
    h.len() >= n.len() && h[..n.len()].eq_ignore_ascii_case(n)
}

/// Parses what a connection has read so far. No allocation; the returned command borrows `buf`.
pub fn parse(buf: &[u8]) -> Request<'_> {
    let Some(end) = find(buf, b"\r\n\r\n") else {
        return if buf.len() >= REQ_MAX {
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
    // the query string is ignored
    let path = path.split(|&b| b == b'?').next().unwrap_or(path);
    match (method, path) {
        (b"GET", b"/") => Request::Index,
        (b"GET", b"/state.json") => Request::State,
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
            if n > LINE_MAX || end + 4 + n > REQ_MAX {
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

/// A command that keys the transmitter or arms it (`call`, `cq`, `arm`: `rp2350-wifi/src/qso.rs`'s commands). The firmware refuses these on the web
/// unless it holds a token, because the page has no authentication.
pub fn is_keying(line: &str) -> bool {
    matches!(
        line.split_ascii_whitespace().next(),
        Some("call" | "cq" | "arm")
    )
}

/// The status line and headers. The body is closed by the connection (`Connection: close`, no length), so a JSON body is streamed with no buffer.
pub fn write_head<W: Write>(
    out: &mut W,
    status: u16,
    ctype: &str,
    len: Option<usize>,
) -> fmt::Result {
    let reason = match status {
        200 => "OK",
        400 => "Bad Request",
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

/// `GET /state.json`: the status and the rows, newest first. Written in pieces: the writer may be a socket.
pub fn render_state<W: Write>(out: &mut W, st: &Status<'_>, ring: &Ring) -> fmt::Result {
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
        ",\"slots\":{},\"dropped\":{},\"heap_kb\":{},\"armed\":{},\"total\":{},\"rows\":[",
        st.slots,
        st.dropped,
        st.heap_kb,
        st.armed,
        ring.total()
    )?;
    for (i, r) in ring.newest_first().enumerate() {
        if i > 0 {
            out.write_char(',')?;
        }
        write!(
            out,
            "{{\"t\":{},\"snr\":{},\"dt\":{},\"hz\":{},\"late\":{},\"m\":",
            r.utc_s, r.snr, r.dt_cs, r.hz, r.late
        )?;
        json_str(out, r.text())?;
        out.write_char('}')?;
    }
    out.write_str("]}")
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
