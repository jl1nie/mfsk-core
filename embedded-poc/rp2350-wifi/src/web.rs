//! The web UI's firmware side: the ring the decode paths feed, the status the page shows, and an HTTP task on port 80.
//!
//! Mode: design. **Built, never run on a board** (2026-12-07). The layer itself (`mfsk-app-shared/src/web_ui.rs`: parser, ring, JSON, the Basic check) is tested on the
//! host and measured on a Cortex-M33 under QEMU; this file is the part that touches a socket, the radio's account and the memory map, and nothing here has run.
//! The RAM audit is `docs/notes/PICO_WEB_UI_MEMORY.md`.
//!
//! - **One connection at a time** (one listening socket): a browser's second, speculative connection is refused or waits, and retries. A slow client holds the socket for
//!   the socket timeout (10 s). Both are known limits, not measured.
//! - **The buffers are in SRAM8** (`memory.x`: `.sram8`, the 4 KB bank at `0x20080000`, outside the 512 KB `RAM` the heap arena, the stacks and every other static
//!   share): the sockets' two buffers, the request, a 256-byte piece and the ring, 3.9 KB. SRAM9 is left whole (the LCD's band, `rp2350-lcd-probe`, is 3.8 KB at 8 rows).
//!   What the web UI does take from `RAM`, and so from core 0's stack (the rest of `RAM`): one more socket in `StackResources` (+352 B, measured from the ELF) and the
//!   task's future (`POOL`, 248 B): about 0.6 KB.
//! - **Every command but `show` and `status` needs the IC-705's account** (`web_ui::needs_account`, HTTP Basic against `icom::USER` / `icom::PASS`; a build with no account
//!   never lets one in): `dial`, `mode`, `icom`, `me` change what the board does, and not only `cq` / `call` / `arm`. The page and `GET /state.json` have no login. HTTP is plain text.
//! - **The state is sent in pieces, not built.** A whole answer is 2.6 KB and a copy of the ring 1.2 KB: more than the bank. The head, then each row, then the tail are each
//!   written into one 256-byte buffer and sent before the next (`web_ui::state_*`); the rows are taken from the ring by sequence number, from the total read at the start, so a
//!   decode that lands meanwhile cannot repeat or reorder a row. The lock is held for one 48-byte row at a time. The body has no `Content-Length`: it ends with the
//!   connection (`Connection: close`).

use core::cell::RefCell;
use core::fmt;
use core::mem::{MaybeUninit, size_of};
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_net::Stack;
use embassy_net::tcp::TcpSocket;
use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_time::{Duration, Timer};

use crate::info;
use crate::web_ui::{self, REQ_MAX, Request, Ring, Row, Status};

/// The latest decodes, **in SRAM8** (`Mem::ring`, handed over by the HTTP task when it starts: a decode before that is not listed). Fed by the decode paths
/// (both cores), read by the HTTP task.
static RING: CriticalSectionMutex<RefCell<Option<&'static mut Ring>>> = CriticalSectionMutex::new(RefCell::new(None));
/// Slots decoded and slots dropped, as the 15 s report reads them from the slotter (`main::report`).
pub static SLOTS: AtomicU32 = AtomicU32::new(0);
pub static DROPPED: AtomicU32 = AtomicU32::new(0);

/// One decode into the ring. `utc_s`: the slot's second of the day. Called where a decode is made (`ft8.rs`, `ft4.rs`).
pub fn push(utc_s: u32, snr_db: f32, dt_s: f32, freq_hz: f32, text: &str, late: bool) {
    let snr = libm::roundf(snr_db).clamp(-128.0, 127.0) as i8;
    let dt_cs = libm::roundf(dt_s * 100.0).clamp(-32768.0, 32767.0) as i16;
    let hz = libm::roundf(freq_hz).clamp(0.0, 65535.0) as u16;
    let row = Row::new(utc_s, snr, dt_cs, hz, late, text);
    RING.lock(|r| {
        if let Some(ring) = r.borrow_mut().as_mut() {
            ring.push(row);
        }
    });
}

/// The slot's second of the day from the slot's start in UTC seconds.
pub fn utc_of_slot(slot_s: i64) -> u32 {
    slot_s.rem_euclid(86_400) as u32
}

// ---- the memory in SRAM8 ------------------------------------------------------------------------------------------------------

/// One piece of an answer, or a head: `web_ui::PIECE_MAX` is the longest the state's pieces get (a host test pins it).
const PIECE: usize = web_ui::PIECE_MAX;
const SOCK_RX: usize = 1024;
const SOCK_TX: usize = 1024;

#[repr(C)]
struct Mem {
    rx: [u8; SOCK_RX],
    tx: [u8; SOCK_TX],
    req: [u8; REQ_MAX],
    out: [u8; PIECE],
    ring: Ring,
}

const _: () = assert!(size_of::<Mem>() <= 4 * 1024, "the web buffers must fit SRAM8");

#[unsafe(link_section = ".sram8")]
static mut MEM: MaybeUninit<Mem> = MaybeUninit::uninit();

/// The buffers, zeroed. Taken once, by the HTTP task.
fn take_mem() -> &'static mut Mem {
    // SAFETY: called once (the task has a pool of one); the section is uninitialised memory that nothing else names, and every byte is written before a reference is made
    unsafe {
        let p = (&raw mut MEM) as *mut Mem;
        core::ptr::write_bytes(p as *mut u8, 0, size_of::<Mem>());
        core::ptr::addr_of_mut!((*p).ring).write(Ring::new());
        &mut *p
    }
}

/// A `fmt::Write` over a slice; an error, not a cut, when it is full.
struct BufW<'a> {
    b: &'a mut [u8],
    n: usize,
}

impl fmt::Write for BufW<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let t = s.as_bytes();
        let end = self.n + t.len();
        if end > self.b.len() {
            return Err(fmt::Error);
        }
        self.b[self.n..end].copy_from_slice(t);
        self.n = end;
        Ok(())
    }
}

async fn write_all(s: &mut TcpSocket<'_>, mut b: &[u8]) -> Result<(), ()> {
    while !b.is_empty() {
        match s.write(b).await {
            Ok(0) | Err(_) => return Err(()),
            Ok(n) => b = &b[n..],
        }
    }
    Ok(())
}

/// A whole response whose body is already in memory: the head (built in `out`), then the body.
async fn send(s: &mut TcpSocket<'_>, out: &mut [u8], status: u16, ctype: &str, body: &[u8]) {
    let mut w = BufW { b: &mut out[..], n: 0 };
    let n = if web_ui::write_head(&mut w, status, ctype, Some(body.len())).is_ok() { w.n } else { 0 };
    if n > 0 && write_all(s, &out[..n]).await.is_ok() {
        let _ = write_all(s, body).await;
    }
}

fn authorised(request: &[u8]) -> bool {
    web_ui::basic_credentials(request).is_some_and(|b64| web_ui::credentials_match(b64, crate::icom::USER, crate::icom::PASS))
}

/// The page's status block, from what the firmware already keeps; `q` is the QSO machines' snapshot (`qso::snapshot`, taken once per answer).
fn status<'a>(q: &'a crate::qso::QsoCopy) -> Status<'a> {
    let cfg = crate::config::get();
    Status {
        utc_s: (crate::ft8::utc_now_ns() / 1_000_000_000).rem_euclid(86_400) as u32,
        dial_hz: cfg.dial,
        source: match cfg.source {
            crate::config::Source::Spy => "spy",
            crate::config::Source::Icom => "icom",
        },
        proto: match cfg.proto {
            crate::config::Proto::Ft8 => "ft8",
            crate::config::Proto::Ft4 => "ft4",
        },
        slots: SLOTS.load(Ordering::Relaxed),
        dropped: DROPPED.load(Ordering::Relaxed),
        heap_kb: crate::ft8::heap_kb() as u32,
        armed: crate::qso::armed(),
        qso: q.status(),
    }
}

async fn serve(s: &mut TcpSocket<'_>, req: &mut [u8], out: &mut [u8]) {
    let mut n = 0;
    loop {
        match s.read(&mut req[n..]).await {
            Ok(0) | Err(_) => return,
            Ok(k) => n += k,
        }
        if !matches!(web_ui::parse(&req[..n]), Request::Incomplete) || n == req.len() {
            break;
        }
    }
    let head = &req[..n];
    match web_ui::parse(head) {
        Request::Index => send(s, out, 200, "text/html; charset=utf-8", web_ui::INDEX_HTML.as_bytes()).await,
        Request::State => {
            // the ring is taken from the HTTP task's own `Mem`, by number: see the module's note
            let total = RING.lock(|r| r.borrow().as_ref().map_or(0, |g| g.total()));
            let mut w = BufW { b: &mut out[..], n: 0 };
            if web_ui::write_head(&mut w, 200, "application/json", None).is_err() {
                return;
            }
            let n = w.n;
            if write_all(s, &out[..n]).await.is_err() {
                return;
            }
            // the status is read once: the pieces that carry it are one snapshot
            let q = crate::qso::snapshot();
            let st = status(&q);
            let pieces: [&dyn Fn(&mut BufW) -> fmt::Result; 4] = [
                &|w| web_ui::state_head(w, &st, total),
                &|w| web_ui::state_qso(w, &st.qso),
                &|w| web_ui::state_qso_next(w, &st.qso),
                &|w| web_ui::state_rows_open(w),
            ];
            for piece in pieces {
                let mut w = BufW { b: &mut out[..], n: 0 };
                if piece(&mut w).is_err() {
                    return;
                }
                let n = w.n;
                if write_all(s, &out[..n]).await.is_err() {
                    return;
                }
            }
            let mut first = true;
            for age in 0..total.min(web_ui::ROWS as u32) {
                let seq = total - 1 - age;
                let Some(row) = RING.lock(|r| r.borrow().as_ref().and_then(|g| g.by_seq(seq))) else {
                    continue;
                };
                let mut w = BufW { b: &mut out[..], n: 0 };
                if web_ui::state_row(&mut w, &row, first).is_err() {
                    return;
                }
                first = false;
                let n = w.n;
                if write_all(s, &out[..n]).await.is_err() {
                    return;
                }
            }
            let mut w = BufW { b: &mut out[..], n: 0 };
            if web_ui::state_tail(&mut w).is_ok() {
                let n = w.n;
                let _ = write_all(s, &out[..n]).await;
            }
        }
        Request::Command(line) => {
            if !web_ui::same_origin(head) {
                info!("web: a command from another site's page was refused");
                send(s, out, 403, "text/plain", b"another site's request").await;
            } else if web_ui::needs_account(line) && !authorised(head) {
                info!("web: a command without the radio's account was refused");
                send(s, out, 401, "text/plain", b"the IC-705 account is needed for this command").await;
            } else {
                match crate::run_command(line) {
                    (_, Ok(())) => send(s, out, 200, "text/plain", b"ok").await,
                    (_, Err(e)) => send(s, out, 400, "text/plain", e.as_bytes()).await,
                }
            }
        }
        // `/events` holds a connection open; this board has one socket, so it answers 404 and the client falls back to `/state.json` (`ZERO2W_WEB_UI.md` 4b)
        Request::NotFound | Request::Events { .. } | Request::Log(_) => send(s, out, 404, "text/plain", b"not found").await,
        Request::TooLarge => send(s, out, 413, "text/plain", b"too large").await,
        Request::BadRequest | Request::Incomplete => send(s, out, 400, "text/plain", b"bad request").await,
    }
}

#[embassy_executor::task]
pub async fn http_task(stack: Stack<'static>) -> ! {
    let Mem { rx, tx, req, out, ring } = take_mem();
    RING.lock(|r| *r.borrow_mut() = Some(ring));
    loop {
        let mut s = TcpSocket::new(stack, &mut rx[..], &mut tx[..]);
        s.set_timeout(Some(Duration::from_secs(10)));
        if s.accept(80).await.is_ok() {
            serve(&mut s, &mut req[..], &mut out[..]).await;
            let _ = s.flush().await;
            s.close();
            // let the FIN go and the client's close arrive before the socket is dropped (a drop is a reset): at most 1 s
            for _ in 0..50 {
                if !s.may_send() && !s.may_recv() {
                    break;
                }
                Timer::after(Duration::from_millis(20)).await;
            }
        }
        s.abort();
    }
}
