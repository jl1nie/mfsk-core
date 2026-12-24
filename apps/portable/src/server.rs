// SPDX-License-Identifier: GPL-3.0-only
//! The display side: a publisher that keeps one copy of the state and fans it out, and an HTTP server in front of it.
//!
//! **One state, computed once, sent to N clients** (`docs/notes/ZERO2W_WEB_UI.md` 4b): the publisher thread takes [`Event`]s from the engine's bounded queue, updates a
//! [`Ring`] and a status, renders `state.json` once and each server-sent event once, and `try_send`s the rendered text to every subscriber. A subscriber whose queue is
//! full (a phone that has stopped reading) is dropped, never waited for; the engine never touches the lock the HTTP threads take.
//!
//! The wire is `mfsk-app-shared`'s `web_ui` (the Pico's): its bounded parser, its pieces of `state.json`, its Basic account check and its page. `GET /events[?since=N]`
//! is the Zero 2 W's addition: the first message is the status, then the rows from sequence number `N` on (`N` is the `total` the client last saw; 0: all the ring keeps),
//! then every change. A client that loses the stream reconnects with the `total` it saw. No HTTP dependency: the parser is the shared one, a thread serves a connection.

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender, TrySendError, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;

use mfsk_app_shared_hosttest::web_ui::{self, Request, Ring};

use crate::engine::{CmdReq, Event, StatusOwned};
use crate::logbook;
use crate::tally::{POTA_NEED, SOTA_NEED};

/// Events the engine may have queued for the publisher before it drops the display's copy.
pub const EVENT_QUEUE: usize = 256;
/// Messages a subscriber may have queued before it is dropped.
pub const SUB_QUEUE: usize = 64;
const MAX_CONNECTIONS: usize = 16;

struct Shared {
    ring: Ring,
    status: StatusOwned,
    json: String,
    subs: Vec<SyncSender<Arc<str>>>,
    /// Subscribers dropped because their queue was full.
    dropped_clients: u32,
}

#[derive(Clone)]
pub struct Hub {
    shared: Arc<Mutex<Shared>>,
}

fn sse(event: &str, id: Option<u32>, data: &str) -> Arc<str> {
    let mut s = String::new();
    if let Some(id) = id {
        s.push_str(&format!("id: {id}\n"));
    }
    s.push_str(&format!("event: {event}\ndata: {data}\n\n"));
    Arc::from(s)
}

fn status_json(st: &StatusOwned, total: u32) -> String {
    let mut s = String::new();
    let status = st.status();
    // the status without the rows: the pieces `state.json` is made of, closed after the qso object
    let _ = web_ui::state_head(&mut s, &status, total);
    let _ = web_ui::state_qso(&mut s, &status.qso);
    let _ = web_ui::state_qso_next(&mut s, &status.qso);
    s.push('}');
    award_json(&mut s, st);
    s.push('}');
    s
}

/// The programmes' counts (`tally`), a field of this build alone: the Pico's `state.json` does not have it.
fn award_json(s: &mut String, st: &StatusOwned) {
    // a reference is letters, digits, `/` and `-` (`ref` refuses the rest): nothing to escape
    let (kind, id) = st
        .reference
        .as_ref()
        .map_or(("", ""), |(k, r)| (*k, r.as_str()));
    s.push_str(&format!(
        ",\"award\":{{\"kind\":\"{kind}\",\"ref\":\"{id}\",\"sota\":{},\"sota_need\":{SOTA_NEED},\"pota\":{},\"pota_need\":{POTA_NEED}}}",
        st.counts.sota, st.counts.pota
    ));
}

/// The whole `state.json`: the shared contract and the counts.
fn state_json(st: &StatusOwned, ring: &Ring) -> String {
    let mut s = String::new();
    let _ = web_ui::render_state(&mut s, &st.status(), ring);
    s.pop();
    award_json(&mut s, st);
    s.push('}');
    s
}

fn row_json(r: &web_ui::Row) -> String {
    let mut s = String::new();
    let _ = web_ui::state_row(&mut s, r, true);
    s
}

impl Hub {
    /// Start the publisher; the engine is given the returned sender.
    pub fn spawn() -> (Hub, SyncSender<Event>) {
        let (tx, rx) = sync_channel::<Event>(EVENT_QUEUE);
        let st = StatusOwned::idle();
        let json = state_json(&st, &Ring::new());
        let shared = Arc::new(Mutex::new(Shared {
            ring: Ring::new(),
            status: st,
            json,
            subs: Vec::new(),
            dropped_clients: 0,
        }));
        let hub = Hub {
            shared: shared.clone(),
        };
        std::thread::Builder::new()
            .name("portable-publisher".into())
            .spawn(move || {
                for ev in rx {
                    let mut g = shared.lock().unwrap();
                    let msg = match ev {
                        Event::Row(r) => {
                            g.ring.push(r);
                            let seq = g.ring.total() - 1;
                            sse("row", Some(seq), &row_json(&r))
                        }
                        Event::Status(s) => {
                            g.status = s;
                            sse("status", None, &status_json(&g.status, g.ring.total()))
                        }
                    };
                    g.json = state_json(&g.status, &g.ring);
                    let mut gone = 0;
                    g.subs.retain(|s| match s.try_send(msg.clone()) {
                        Ok(()) => true,
                        Err(TrySendError::Full(_)) => {
                            gone += 1;
                            false
                        }
                        Err(TrySendError::Disconnected(_)) => false,
                    });
                    g.dropped_clients += gone;
                }
            })
            .expect("spawn the publisher");
        (hub, tx)
    }

    /// The whole `state.json`, as last rendered.
    pub fn state_json(&self) -> String {
        self.shared.lock().unwrap().json.clone()
    }

    pub fn dropped_clients(&self) -> u32 {
        self.shared.lock().unwrap().dropped_clients
    }

    pub fn subscribers(&self) -> usize {
        self.shared.lock().unwrap().subs.len()
    }

    /// Register a subscriber with a queue of `cap`: the messages that bring it up to date (the status, then the rows from `since` on), and the receiver for what follows.
    /// Taken under one lock, so no event falls between the two.
    pub fn subscribe(&self, since: u32, cap: usize) -> (Vec<Arc<str>>, Receiver<Arc<str>>) {
        let mut g = self.shared.lock().unwrap();
        let total = g.ring.total();
        let mut first = vec![sse("status", None, &status_json(&g.status, total))];
        // the ring keeps the last ROWS: a `since` from long ago would walk the rest for nothing, under the lock
        for seq in since.max(total.saturating_sub(web_ui::ROWS as u32))..total {
            if let Some(r) = g.ring.by_seq(seq) {
                first.push(sse("row", Some(seq), &row_json(&r)));
            }
        }
        let (tx, rx) = sync_channel(cap);
        g.subs.push(tx);
        (first, rx)
    }
}

/// The account the web asks for (HTTP Basic, plain text: the Pico's trust model, `web_ui`'s note). None: no command that changes anything is let in.
#[derive(Clone)]
pub struct Account {
    pub user: String,
    pub pass: String,
}

pub struct Server {
    pub addr: std::net::SocketAddr,
    stop: Arc<AtomicBool>,
}

impl Server {
    /// Serve on `listener` until [`Server::stop`].
    pub fn spawn(
        listener: TcpListener,
        hub: Hub,
        cmd_tx: SyncSender<CmdReq>,
        account: Option<Account>,
        log_dir: Option<PathBuf>,
    ) -> Server {
        let addr = listener.local_addr().expect("a bound listener");
        let stop = Arc::new(AtomicBool::new(false));
        let flag = stop.clone();
        let open = Arc::new(AtomicUsize::new(0));
        std::thread::Builder::new()
            .name("portable-http".into())
            .spawn(move || {
                for conn in listener.incoming() {
                    if flag.load(Ordering::Relaxed) {
                        break;
                    }
                    let Ok(mut c) = conn else { continue };
                    if open.fetch_add(1, Ordering::AcqRel) >= MAX_CONNECTIONS {
                        open.fetch_sub(1, Ordering::AcqRel);
                        let _ = c.write_all(
                            b"HTTP/1.1 503 Service Unavailable\r\nConnection: close\r\n\r\n",
                        );
                        continue;
                    }
                    let (hub, cmd_tx, account, open, log_dir) = (
                        hub.clone(),
                        cmd_tx.clone(),
                        account.clone(),
                        open.clone(),
                        log_dir.clone(),
                    );
                    let _ = std::thread::Builder::new()
                        .name("portable-conn".into())
                        .spawn(move || {
                            let _ =
                                serve_one(c, &hub, &cmd_tx, account.as_ref(), log_dir.as_deref());
                            open.fetch_sub(1, Ordering::AcqRel);
                        });
                }
            })
            .expect("spawn the http thread");
        Server { addr, stop }
    }

    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
        // wake the accept loop
        let _ = TcpStream::connect(self.addr);
    }
}

/// The page.
pub const INDEX_HTML: &str = include_str!("../assets/index.html");

/// The largest log file a download reads whole (a day of `ALL.TXT` on a busy band is a few MB).
const LOG_DOWNLOAD_MAX: u64 = 16 << 20;

fn respond(c: &mut TcpStream, status: u16, ctype: &str, body: &[u8]) -> std::io::Result<()> {
    let mut head = String::new();
    let _ = web_ui::write_head(&mut head, status, ctype, Some(body.len()));
    c.write_all(head.as_bytes())?;
    c.write_all(body)
}

fn authorised(req: &[u8], account: Option<&Account>) -> bool {
    account.is_some_and(|a| {
        web_ui::basic_credentials(req)
            .is_some_and(|b64| web_ui::credentials_match(b64, &a.user, &a.pass))
    })
}

fn serve_one(
    mut c: TcpStream,
    hub: &Hub,
    cmd_tx: &SyncSender<CmdReq>,
    account: Option<&Account>,
    log_dir: Option<&Path>,
) -> std::io::Result<()> {
    c.set_read_timeout(Some(Duration::from_secs(5)))?;
    c.set_write_timeout(Some(Duration::from_secs(5)))?;
    let mut buf = [0u8; web_ui::HOST_REQ_MAX];
    let mut n = 0;
    loop {
        let k = c.read(&mut buf[n..])?;
        if k == 0 {
            return Ok(());
        }
        n += k;
        if !matches!(
            web_ui::parse_with(&buf[..n], web_ui::HOST_REQ_MAX),
            Request::Incomplete
        ) || n == buf.len()
        {
            break;
        }
    }
    let head = &buf[..n];
    match web_ui::parse_with(head, web_ui::HOST_REQ_MAX) {
        // this server's own page (touch, responsive, one file with nothing outside it): the Pico's `INDEX_HTML` is a 1 KB poller for its one socket
        Request::Index => respond(
            &mut c,
            200,
            "text/html; charset=utf-8",
            INDEX_HTML.as_bytes(),
        ),
        // the log directory: the list, or one file as a download. Reads, so no account (the same as `state.json`); the name was checked by the parser and again here.
        Request::Log(name) => {
            let Some(dir) = log_dir else {
                return respond(&mut c, 404, "text/plain", b"no log on this server");
            };
            if name.is_empty() {
                let mut t = String::new();
                for (n, len) in logbook::list_files(dir) {
                    t.push_str(&format!("{n} {len}\n"));
                }
                return respond(&mut c, 200, "text/plain", t.as_bytes());
            }
            if !logbook::is_log_file(name) {
                return respond(&mut c, 404, "text/plain", b"not a log file");
            }
            match std::fs::metadata(dir.join(name)) {
                Ok(m) if m.len() > LOG_DOWNLOAD_MAX => {
                    respond(&mut c, 413, "text/plain", b"too large")
                }
                Ok(_) => {
                    match std::fs::read(dir.join(name)) {
                        Ok(body) => {
                            let mut h = String::new();
                            let _ = web_ui::write_head(
                                &mut h,
                                200,
                                "application/octet-stream",
                                Some(body.len()),
                            );
                            // one more header before the blank line: the browser saves it under its own name
                            let h = h.replacen("\r\n\r\n", &format!("\r\nContent-Disposition: attachment; filename=\"{name}\"\r\n\r\n"), 1);
                            c.write_all(h.as_bytes())?;
                            c.write_all(&body)
                        }
                        Err(_) => respond(&mut c, 404, "text/plain", b"not found"),
                    }
                }
                Err(_) => respond(&mut c, 404, "text/plain", b"not found"),
            }
        }
        Request::State => respond(&mut c, 200, "application/json", hub.state_json().as_bytes()),
        Request::Events { since } => {
            let mut h = String::new();
            let _ = web_ui::write_head(&mut h, 200, "text/event-stream", None);
            c.write_all(h.as_bytes())?;
            let (first, rx) = hub.subscribe(since, SUB_QUEUE);
            for m in first {
                c.write_all(m.as_bytes())?;
            }
            loop {
                match rx.recv_timeout(Duration::from_secs(15)) {
                    Ok(m) => c.write_all(m.as_bytes())?,
                    Err(RecvTimeoutError::Timeout) => c.write_all(b": keepalive\n\n")?,
                    // dropped by the publisher (the queue was full): the client reconnects with the total it saw
                    Err(RecvTimeoutError::Disconnected) => return Ok(()),
                }
            }
        }
        Request::Command(line) => {
            if !web_ui::same_origin(head) {
                return respond(&mut c, 403, "text/plain", b"another site's request");
            }
            if web_ui::needs_account(line) && !authorised(head, account) {
                return respond(
                    &mut c,
                    401,
                    "text/plain",
                    b"the account is needed for this command",
                );
            }
            let (rtx, rrx) = sync_channel(1);
            match cmd_tx.try_send(CmdReq {
                line: line.to_string(),
                reply: rtx,
            }) {
                Ok(()) => {}
                Err(_) => return respond(&mut c, 503, "text/plain", b"busy"),
            }
            match rrx.recv_timeout(Duration::from_secs(3)) {
                Ok(Ok(s)) => respond(&mut c, 200, "text/plain", s.as_bytes()),
                Ok(Err(e)) => respond(&mut c, 400, "text/plain", e.as_bytes()),
                Err(_) => respond(&mut c, 504, "text/plain", b"the slot path did not answer"),
            }
        }
        Request::NotFound => respond(&mut c, 404, "text/plain", b"not found"),
        Request::TooLarge => respond(&mut c, 413, "text/plain", b"too large"),
        Request::BadRequest | Request::Incomplete => {
            respond(&mut c, 400, "text/plain", b"bad request")
        }
    }
}
