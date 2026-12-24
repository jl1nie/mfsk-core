// SPDX-License-Identifier: GPL-3.0-only
//! An Icom radio's network remote (LAN / WLAN) as an audio source, a transmit sink and a CAT line, for the Zero 2 W and the host. A std port of
//! `embedded-poc/rp2350-wifi/src/icom.rs` (the Pico's async client, tried against an IC-705 on 2026-12-06: login, 8 kHz PCM both ways, CI-V, a 4-minute run, transmissions
//! into a dummy load; `docs/notes/IC705_NETWORK_REMOTE.md`). The packet layouts, ids, sequence numbers, pings and idles are that file's, byte for byte; what differs is the
//! plumbing: threads and channels instead of embassy tasks, and the radio's audio as `i16` chunks for [`crate::radio::RadioAir`].
//!
//! The protocol as wfview implements it (gitlab.com/eliggett/wfview, commit e2235b27, GPL-3.0; read, not copied), see `icom.rs`'s header for the file and line list.
//!
//! **This port has not been run against a radio.** It is tested against a simulated radio written from `icom.rs`'s reading of the protocol (login, capabilities, stream
//! request, status, audio both ways, CI-V): the same reading on both sides, so it shows the port is consistent with the Pico's client and that the plumbing (a lost packet, a
//! refused login, a CI-V request, the TX stream) works, not that the radio agrees.
//!
//! Account: the radio's network user and password (never printed, never stored by this module).

use crate::audio::{AudioIn, AudioOut, ChunkQueue, ChunkSink, StreamClock, TimedQueue};
use crate::cat::Cat;
use crate::clock::raw_ns;
use mfsk_app_shared_hosttest::civ_frame;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, SyncSender, channel, sync_channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// `passcode()`'s table (`include/icomudpbase.h` 190-199): the characters 32-126 mapped, everything else 0.
const PASSCODE: [u8; 95] = [
    0x47, 0x5d, 0x4c, 0x42, 0x66, 0x20, 0x23, 0x46, 0x4e, 0x57, 0x45, 0x3d, 0x67, 0x76, 0x60, 0x41,
    0x62, 0x39, 0x59, 0x2d, 0x68, 0x7e, 0x7c, 0x65, 0x7d, 0x49, 0x29, 0x72, 0x73, 0x78, 0x21, 0x6e,
    0x5a, 0x5e, 0x4a, 0x3e, 0x71, 0x2c, 0x2a, 0x54, 0x3c, 0x3a, 0x63, 0x4f, 0x43, 0x75, 0x27, 0x79,
    0x5b, 0x35, 0x70, 0x48, 0x6b, 0x56, 0x6f, 0x34, 0x32, 0x6c, 0x30, 0x61, 0x6d, 0x7b, 0x2f, 0x4b,
    0x64, 0x38, 0x2b, 0x2e, 0x50, 0x40, 0x3f, 0x55, 0x33, 0x37, 0x25, 0x77, 0x24, 0x26, 0x74, 0x6a,
    0x28, 0x53, 0x4d, 0x69, 0x22, 0x5c, 0x44, 0x31, 0x36, 0x58, 0x3b, 0x7a, 0x51, 0x5f, 0x52,
];

/// A username or password as the radio wants it: each of the first 16 characters `c` at `i` becomes `table[c + i]` (wrapped past 126).
pub fn passcode(s: &str, out: &mut [u8]) {
    for (i, &c) in s.as_bytes().iter().take(16).enumerate() {
        let mut p = c as usize + i;
        if p > 126 {
            p = 32 + p % 127;
        }
        out[i] = if (32..127).contains(&p) {
            PASSCODE[p - 32]
        } else {
            0
        };
    }
}

/// The radio's control port (wfview's default; the CI-V and audio ports come in its status packet).
pub const CONTROL_PORT: u16 = 50001;
/// Samples of a transmit audio packet (20 ms at 8 kHz).
pub const BLOCK: usize = 160;
/// The radio's TX buffer, asked for in the stream request (the IC-705 measurement: 150 ms).
pub const BUFFER_MS: u32 = 150;
/// Blocks that may wait between [`NetOut::write`] and the session thread (each 20 ms): the writer's pacing, and part of the lead.
const OUT_QUEUE: usize = 2;
/// Lost audio packets filled with silence (the slot's clock goes on); the Pico gave up past 25, a host keeps its timeline up to this.
const FILL_MAX: u16 = 500;
const PTT_OFF: &[u8] = &[0x1c, 0x00, 0x00];
/// A CI-V command is given up after this long (its answer never came, or the session was down).
const CIV_TIMEOUT: Duration = Duration::from_secs(2);
/// It is sent again after this long without an answer (a lost packet; the usual answer takes a few ms on a LAN): every command used here can be repeated.
const CIV_AGAIN: Duration = Duration::from_millis(200);

pub(crate) fn hdr(b: &mut [u8], len: u32, typ: u16, seq: u16, sent: u32, rcvd: u32) {
    b[0..4].copy_from_slice(&len.to_le_bytes());
    b[4..6].copy_from_slice(&typ.to_le_bytes());
    b[6..8].copy_from_slice(&seq.to_le_bytes());
    b[8..12].copy_from_slice(&sent.to_le_bytes());
    b[12..16].copy_from_slice(&rcvd.to_le_bytes());
}
pub(crate) fn le16(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}
pub(crate) fn le32(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]])
}
pub(crate) fn be16(b: &[u8], i: usize) -> u16 {
    u16::from_be_bytes([b[i], b[i + 1]])
}

/// One stream's ids and tracked sequence (`icomudpbase.cpp`): `my` from the client's address and the socket's port, `remote` the radio's from its I-am-here.
struct Ids {
    my: u32,
    remote: u32,
    seq: u16,
    here: bool,
    ready: bool,
    /// Our own ping's sequence (`pingSendSeq`), moved on when the radio answers it.
    ping_seq: u16,
    t_ping: Option<Instant>,
}
impl Ids {
    fn new(ip: [u8; 4], port: u16) -> Self {
        Self {
            my: (ip[2] as u32) << 24 | (ip[3] as u32) << 16 | port as u32,
            remote: 0,
            seq: 1,
            here: false,
            ready: false,
            ping_seq: 0,
            t_ping: None,
        }
    }
}

/// A UDP socket, non-blocking, and where it sends.
struct Link {
    s: UdpSocket,
    to: SocketAddr,
}
impl Link {
    fn send(&self, b: &[u8]) {
        let _ = self.s.send_to(b, self.to);
    }
    fn recv(&self, buf: &mut [u8]) -> Option<usize> {
        match self.s.recv_from(buf) {
            Ok((n, from)) if from.ip() == self.to.ip() => Some(n),
            _ => None,
        }
    }
    fn control(&self, id: &Ids, typ: u16, seq: u16) {
        let mut b = [0u8; 0x10];
        hdr(&mut b, 0x10, typ, seq, id.my, id.remote);
        self.send(&b);
    }
    /// A tracked packet (`len` bytes, `body` from 0x10 on): the stream's sequence in its header.
    fn tracked(&self, id: &mut Ids, body: &[u8], len: usize) {
        let mut buf = vec![0u8; len];
        hdr(&mut buf[..0x10], len as u32, 0, id.seq, id.my, id.remote);
        buf[0x10..len].copy_from_slice(&body[..len - 0x10]);
        id.seq = id.seq.wrapping_add(1);
        self.send(&buf);
    }
    /// The radio's control packets every stream answers: I-am-here (answered with are-you-ready, seq 1), I-am-ready, its pings (echoed with reply 1). True if `p` was one.
    fn common(&self, id: &mut Ids, p: &[u8]) -> bool {
        if p.len() < 0x10 {
            return true;
        }
        let (n, typ, seq) = (le32(p, 0), le16(p, 4), le16(p, 6));
        if n == 0x10 && typ == 0x04 {
            id.remote = le32(p, 8);
            id.here = true;
            self.control(id, 0x06, 1);
            return true;
        }
        if n == 0x10 && typ == 0x06 {
            id.ready = true;
            return true;
        }
        if n == 0x15 && typ == 0x07 {
            if p[0x10] == 0 {
                let mut b = [0u8; 0x15];
                hdr(&mut b, 0x15, 0x07, seq, id.my, id.remote);
                b[0x10] = 1;
                b[0x11..0x15].copy_from_slice(&p[0x11..0x15]);
                self.send(&b);
            } else if p[0x10] == 1 && seq == id.ping_seq {
                id.ping_seq = id.ping_seq.wrapping_add(1);
            }
            return true;
        }
        false
    }
    /// Our own ping (`icomudpbase.cpp` 416-432), every 500 ms on the control and the audio stream: without them the IC-705 stopped the audio 90 s in (2026-12-06).
    fn ping(&self, id: &mut Ids, now: Instant) {
        if !id.here
            || id
                .t_ping
                .is_some_and(|t| now - t < Duration::from_millis(500))
        {
            return;
        }
        let ms = (SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_millis())
            % 86_400_000) as u32;
        let mut b = [0u8; 0x15];
        hdr(&mut b, 0x15, 0x07, id.ping_seq, id.my, id.remote);
        b[0x11..0x15].copy_from_slice(&ms.to_le_bytes());
        self.send(&b);
        id.t_ping = Some(now);
    }
}

/// The 0x10..0x20 block of the token, login and conninfo packets: payload size (BE), request 0x01, the kind, `innerseq` (BE), `tokrequest`, `token`.
fn auth_block(b: &mut [u8], len: usize, kind: u8, auth: &mut u16, tokreq: u16, token: u32) {
    b[0..4].copy_from_slice(&((len - 0x10) as u32).to_be_bytes());
    b[4] = 0x01;
    b[5] = kind;
    b[6..8].copy_from_slice(&auth.to_be_bytes());
    *auth = auth.wrapping_add(1);
    b[0x0a..0x0c].copy_from_slice(&tokreq.to_le_bytes());
    b[0x0c..0x10].copy_from_slice(&token.to_le_bytes());
}

/// The radio's CI-V frames to this controller (`FE FE E0 <radio> <command> ... FD`), whole ones in a stream.
fn civ_frames(d: &[u8]) -> Vec<Vec<u8>> {
    let mut out = vec![];
    let mut d = d;
    while let Some(a) = d.windows(2).position(|w| w == [0xfe, 0xfe]) {
        let Some(e) = d[a..].iter().position(|&x| x == 0xfd) else {
            return out;
        };
        let f = &d[a..a + e + 1];
        d = &d[a + e + 1..];
        if f.len() >= 6 && f[2] == civ_frame::CTRL_ADDR {
            out.push(f.to_vec());
        }
    }
    out
}

/// What the session thread is asked: a CI-V command (the bytes after `FE FE <radio> E0`, before `FD`), where the radio's answer goes, and when nobody waits for it any more.
/// **An expired request is never sent**: a PTT on that was asked for while the link was down must not key the radio when it comes back.
struct CivRequest {
    cmd: Vec<u8>,
    reply: Sender<Vec<u8>>,
    expires: Instant,
}

/// Is `f` the radio's answer to `cmd`? A read is answered by its own command (or `FA`), a setting by `FB` / `FA`: an `FB` left over from a setting that was sent twice does not
/// answer the read that follows.
fn answers(cmd: &[u8], f: &[u8]) -> bool {
    let read = matches!(cmd, [0x03] | [0x1c, 0x00] | [0x23, 0x00]);
    f[4] == civ_frame::NG || (f[4] == if read { cmd[0] } else { civ_frame::OK })
}

/// Whether the session is up, and why not.
#[derive(Default)]
pub struct Health {
    pub up: AtomicBool,
    pub last: Mutex<String>,
}

/// The account and the radio.
#[derive(Clone)]
pub struct Config {
    pub radio: SocketAddr,
    pub user: String,
    pub pass: String,
}

impl Config {
    /// `host` or `host:port` (the control port defaults to 50001).
    pub fn new(host: &str, user: &str, pass: &str) -> Result<Self, String> {
        let h = if host.contains(':') {
            host.to_string()
        } else {
            format!("{host}:{CONTROL_PORT}")
        };
        let radio = h
            .to_socket_addrs()
            .map_err(|e| format!("{host}: {e}"))?
            .next()
            .ok_or_else(|| format!("{host}: no address"))?;
        Ok(Config {
            radio,
            user: user.into(),
            pass: pass.into(),
        })
    }
}

/// The three halves of a connection, for [`crate::radio::RadioAir::new`].
pub struct Parts {
    pub audio_in: NetIn,
    pub audio_out: NetOut,
    pub cat: IcomCat,
    pub health: Arc<Health>,
}

/// Start the session thread (it keeps trying to connect, and reconnects when the stream stops).
pub fn connect(cfg: Config) -> Result<Parts, String> {
    let (mut sink, q) = ChunkQueue::new();
    let anchor = Arc::new(AtomicI64::new(0));
    let mut clock = StreamClock::new(anchor.clone());
    let (out_tx, out_rx) = sync_channel::<Vec<i16>>(OUT_QUEUE);
    let (req_tx, req_rx) = channel::<CivRequest>();
    let health = Arc::new(Health::default());
    let h = health.clone();
    std::thread::Builder::new()
        .name("icom".into())
        .spawn(move || {
            loop {
                let r = session(&cfg, &mut sink, &mut clock, &out_rx, &req_rx, &h);
                // what the old stream's samples said of the clock is nothing for the next one's
                clock.stop();
                let was_up = h.up.swap(false, Ordering::Relaxed);
                if let Err(e) = r {
                    if was_up {
                        eprintln!("radio: the link went down: {e}; connecting again");
                    }
                    if let Ok(mut l) = h.last.lock() {
                        *l = e;
                    }
                }
                // the engine side is gone: stop
                if sink.is_closed() {
                    return;
                }
                std::thread::sleep(Duration::from_secs(2));
            }
        })
        .map_err(|e| e.to_string())?;
    Ok(Parts {
        audio_in: NetIn {
            q: TimedQueue::new(q, anchor),
            health: health.clone(),
        },
        audio_out: NetOut { tx: out_tx },
        cat: IcomCat {
            req: req_tx,
            addr: civ_frame::IC705_ADDR,
        },
        health,
    })
}

/// The radio's audio as 8 kHz chunks.
pub struct NetIn {
    q: TimedQueue,
    health: Arc<Health>,
}
impl AudioIn for NetIn {
    fn read(&mut self, n: usize, wait: Duration) -> Vec<i16> {
        self.q.read(n, wait)
    }
    fn flush(&mut self) -> usize {
        self.q.flush()
    }
    fn seek(&mut self, utc_ms: i64) -> usize {
        self.q.seek(utc_ms)
    }
    fn skip(&mut self, n: usize) {
        self.q.skip(n)
    }
    fn timed(&self) -> bool {
        self.q.timed()
    }
    fn behind(&self) -> usize {
        self.q.behind()
    }
    fn up(&self) -> bool {
        self.health.up.load(Ordering::Relaxed)
    }
    fn dropped(&self) -> u64 {
        self.q.dropped()
    }
}

/// The transmit audio: blocks of 20 ms for the session thread, which sends one every 20 ms (silence when none): `write` blocks while two wait, which is the pacing.
pub struct NetOut {
    tx: SyncSender<Vec<i16>>,
}
impl AudioOut for NetOut {
    fn write(&mut self, samples: &[i16]) -> Result<(), String> {
        for b in samples.chunks(BLOCK) {
            let mut v = b.to_vec();
            v.resize(BLOCK, 0);
            self.tx
                .send(v)
                .map_err(|_| "the session ended".to_string())?;
        }
        Ok(())
    }
    /// The radio's TX buffer ([`BUFFER_MS`]) plus the blocks that wait in the queue: the audio is heard about this long after `write` returns.
    fn lead_ms(&self) -> i64 {
        BUFFER_MS as i64 + OUT_QUEUE as i64 * 20
    }
}

/// CAT over the radio's CI-V stream.
pub struct IcomCat {
    req: Sender<CivRequest>,
    addr: u8,
}

impl IcomCat {
    /// A command and the radio's answer frame (`FE FE E0 <radio> ... FD`); an error after 2 s.
    fn ask(&self, cmd: &[u8]) -> Result<Vec<u8>, String> {
        let (tx, rx) = channel();
        self.req
            .send(CivRequest {
                cmd: cmd.to_vec(),
                reply: tx,
                expires: Instant::now() + CIV_TIMEOUT,
            })
            .map_err(|_| "the session ended".to_string())?;
        match rx.recv_timeout(CIV_TIMEOUT) {
            Ok(f) => Ok(f),
            Err(RecvTimeoutError::Timeout) => Err(format!("CI-V: no answer to {:02x?}", cmd)),
            Err(_) => Err("the session ended".into()),
        }
    }
    fn ask_ok(&self, cmd: &[u8]) -> Result<(), String> {
        let f = self.ask(cmd)?;
        match civ_frame::parse(&f, self.addr) {
            Some(civ_frame::Event::Ok) => Ok(()),
            other => Err(format!("CI-V: the radio refused {:02x?} ({other:?})", cmd)),
        }
    }
    /// USB with the data flag (what a digital mode wants), as the Pico's `mode usb-d`.
    pub fn set_usb_data(&self) -> Result<(), String> {
        self.ask_ok(&[0x06, 0x01, 0x01])?;
        self.ask_ok(&[0x1a, 0x06, 0x01, 0x01])
    }
}

impl Cat for IcomCat {
    fn set_dial(&mut self, hz: u32) -> Result<(), String> {
        let mut c = vec![0x05];
        c.extend_from_slice(&civ_frame::freq_to_bcd_le(hz));
        self.ask_ok(&c)?;
        let got = self.dial()?;
        if got != hz {
            return Err(format!("CI-V: asked for {hz} Hz, the radio is at {got} Hz"));
        }
        Ok(())
    }
    fn dial(&mut self) -> Result<u32, String> {
        let f = self.ask(&[0x03])?;
        match civ_frame::parse(&f, self.addr) {
            Some(civ_frame::Event::Freq(hz)) => Ok(hz),
            other => Err(format!("CI-V: frequency answered {other:?}")),
        }
    }
    fn ptt(&mut self, on: bool) -> Result<(), String> {
        self.ask_ok(&[0x1c, 0x00, on as u8])?;
        // `FB` says understood; the read-back says keyed
        let f = self.ask(&[0x1c, 0x00])?;
        match civ_frame::parse(&f, self.addr) {
            Some(civ_frame::Event::Ptt(p)) if p == on => Ok(()),
            other => Err(format!(
                "CI-V: asked to {}, the radio says {other:?}",
                if on { "key" } else { "unkey" }
            )),
        }
    }
    fn keepalive(&mut self) -> Result<(), String> {
        // the IC-705's own timeout is not known to need it; a cheap read says the link is up
        self.ask(&[0x1c, 0x00]).map(|_| ())
    }
    fn gps_utc(&mut self) -> Result<Option<i64>, String> {
        let f = self.ask(&[0x23, 0x00])?;
        Ok(crate::cat::gps_utc_of(&f))
    }
}

/// One session: log in, ask for the 8 kHz audio, run until the stream stops or a step fails. `Ok` when it ended by itself.
fn session(
    cfg: &Config,
    sink: &mut ChunkSink,
    clock: &mut StreamClock,
    out_rx: &Receiver<Vec<i16>>,
    req_rx: &Receiver<CivRequest>,
    health: &Health,
) -> Result<(), String> {
    // the local address the radio sees: a connected socket tells it
    let probe = UdpSocket::bind("0.0.0.0:0").map_err(|e| e.to_string())?;
    probe
        .connect(cfg.radio)
        .map_err(|e| format!("{}: {e}", cfg.radio))?;
    let ip = match probe.local_addr().map_err(|e| e.to_string())?.ip() {
        std::net::IpAddr::V4(v) => v.octets(),
        _ => return Err("IPv4 only".into()),
    };
    drop(probe);
    let sock = || -> Result<UdpSocket, String> {
        let s = UdpSocket::bind("0.0.0.0:0").map_err(|e| e.to_string())?;
        s.set_nonblocking(true).map_err(|e| e.to_string())?;
        Ok(s)
    };
    let (cs, as_, vs) = (sock()?, sock()?, sock()?);
    let port = |s: &UdpSocket| s.local_addr().map(|a| a.port()).unwrap_or(0);
    let (cport, aport, vport) = (port(&cs), port(&as_), port(&vs));
    let radio_ip = cfg.radio.ip();
    let ctl = Link {
        s: cs,
        to: cfg.radio,
    };
    let mut aud = Link {
        s: as_,
        to: SocketAddr::new(radio_ip, 0),
    };
    let mut civ = Link {
        s: vs,
        to: SocketAddr::new(radio_ip, 0),
    };
    let (mut c, mut a, mut v) = (
        Ids::new(ip, cport),
        Ids::new(ip, aport),
        Ids::new(ip, vport),
    );
    let mut seq_b: u16 = 0;
    let mut civ_addr: u8 = civ_frame::IC705_ADDR;
    let (mut civ_data, mut t_open, mut t_vidle) = (false, None::<Instant>, Instant::now());
    // the CI-V requests: commands waiting, the one on the radio and who waits for it
    let mut waiting: std::collections::VecDeque<CivRequest> = Default::default();
    let mut current: Option<(CivRequest, Instant)> = None;
    // what was asked or to be played while there was no session is not for this one
    while out_rx.try_recv().is_ok() {}
    let mut auth: u16 = 0x30;
    let tokreq: u16 = (SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(1, |d| d.as_micros() as u16))
        | 1;
    let mut token: u32 = 0;
    let mut asked = false;
    let mut body = [0u8; 0x80];
    let (mut pc, mut pa, mut pv) = (vec![0u8; 2048], vec![0u8; 2048], vec![0u8; 2048]);
    let (mut t_ayt, mut t_idle, mut t_tok) = (None::<Instant>, Instant::now(), Instant::now());
    let t_start = Instant::now();
    let mut logged_in = false;
    let mut last_seq: Option<u16> = None;
    // this session's samples are a run of the sink's stream from here on, with a clock of their own
    clock.start(sink.count());
    let (mut first_audio, mut t_audio) = (true, Instant::now());
    let mut t_audio_start = Instant::now();
    let mut next_block = Instant::now();
    let mut aseq: u16 = 0;
    let result: Result<(), String> = loop {
        let now = Instant::now();
        if !logged_in && now - t_start > Duration::from_secs(30) {
            break Err("no answer from the radio in 30 s".into());
        }
        // logged in and asked for the audio, but none in 45 s: the radio still holds an earlier session
        if logged_in && first_audio && now - t_start > Duration::from_secs(45) {
            break Err(
                "logged in but no audio in 45 s (the radio busy with an earlier session?)".into(),
            );
        }
        let due =
            |t: &Option<Instant>, ms: u64| t.is_none_or(|t| now - t > Duration::from_millis(ms));
        if !c.here && due(&t_ayt, 500) {
            ctl.control(&c, 0x03, 0);
            t_ayt = Some(now);
        }
        if aud.to.port() != 0 && !a.here && due(&t_ayt, 500) {
            aud.control(&a, 0x03, 0);
            t_ayt = Some(now);
        }
        if civ.to.port() != 0 && !v.here && due(&t_ayt, 400) {
            civ.control(&v, 0x03, 0);
        }
        if v.ready {
            // open (magic 0x04) every 100 ms until CI-V data comes back (`icomudpcivdata.cpp` 85-105, 131-140)
            if !civ_data && due(&t_open, 100) {
                if t_open.is_none() {
                    // never keyed by an earlier session that ended mid-frame
                    waiting.push_front(CivRequest {
                        cmd: PTT_OFF.to_vec(),
                        reply: channel().0,
                        expires: now + Duration::from_secs(30),
                    });
                }
                let b = [0xc0, 0x01, 0, (seq_b >> 8) as u8, seq_b as u8, 0x04];
                seq_b = seq_b.wrapping_add(1);
                civ.tracked(&mut v, &b, 0x16);
                t_open = Some(now);
            }
            while let Ok(r) = req_rx.try_recv() {
                waiting.push_back(r);
            }
            // a request that nobody is waiting for any more is dropped, sent or not; one answer in flight at a time (the radio's frames carry no id)
            waiting.retain(|r| now < r.expires);
            if current.as_ref().is_some_and(|(r, _)| now >= r.expires) {
                current = None;
            }
            // no answer yet: the command or its answer was lost
            if let Some((r, sent)) = &mut current
                && now - *sent > CIV_AGAIN
            {
                civ_send(&civ, &mut v, &mut seq_b, civ_addr, &r.cmd);
                *sent = now;
            }
            // the commands go once an open has been sent: the radio sends nothing of its own after the open, so its answer is what tells the stream is open
            if t_open.is_some()
                && current.is_none()
                && let Some(r) = waiting.pop_front()
            {
                civ_send(&civ, &mut v, &mut seq_b, civ_addr, &r.cmd);
                current = Some((r, now));
            }
            if now - t_vidle > Duration::from_millis(100) {
                civ.tracked(&mut v, &[], 0x10);
                t_vidle = now;
            }
            civ.ping(&mut v, now);
        }
        ctl.ping(&mut c, now);
        if aud.to.port() != 0 {
            aud.ping(&mut a, now);
        }
        // the audio came but the CI-V has not answered in 15 s: the radio gave this session its audio and kept the CI-V with an earlier one
        if !first_audio && !civ_data && now - t_audio_start > Duration::from_secs(15) {
            break Err(
                "the audio but no CI-V answer in 15 s (the radio holds it for an earlier session?)"
                    .into(),
            );
        }
        // the stream stopped (no audio for 5 s): leave, and the caller makes a new session
        if !first_audio && now - t_audio > Duration::from_secs(5) {
            break Err("no audio for 5 s".into());
        }
        // an idle every 100 ms on the control stream (tracked), the token renewed every 60 s
        if c.ready && now - t_idle > Duration::from_millis(100) {
            ctl.tracked(&mut c, &[], 0x10);
            t_idle = now;
        }
        if token != 0 && now - t_tok > Duration::from_secs(60) {
            body[..0x30].fill(0);
            auth_block(&mut body, 0x40, 0x05, &mut auth, tokreq, token);
            body[0x14..0x16].copy_from_slice(&0x0798u16.to_be_bytes());
            ctl.tracked(&mut c, &body[..0x30], 0x40);
            t_tok = now;
        }
        // the transmit audio: a block every 20 ms once the radio's audio stream is up, silence when none is waiting (wfview streams all the time)
        // before the stream is up there is nothing to keep pace with: the clock starts when it does (no burst of owed blocks)
        if first_audio || !a.here {
            next_block = now;
        } else {
            let mut sent = 0;
            while next_block <= now && sent < 5 {
                let blk = out_rx.try_recv().unwrap_or_else(|_| vec![0i16; BLOCK]);
                let len = 0x18 + 2 * BLOCK;
                let mut pkt = vec![0u8; len];
                // ident 0x0080 (0x9781 only for a 0xA0-byte payload), the packet's sequence (BE), 0, the length (BE), the samples (LE)
                let b = &mut pkt[0x10..];
                b[0..2].copy_from_slice(&0x0080u16.to_le_bytes());
                b[2..4].copy_from_slice(&aseq.to_be_bytes());
                b[6..8].copy_from_slice(&((2 * BLOCK) as u16).to_be_bytes());
                for (i, x) in blk.iter().take(BLOCK).enumerate() {
                    b[8 + 2 * i..10 + 2 * i].copy_from_slice(&x.to_le_bytes());
                }
                aseq = aseq.wrapping_add(1);
                hdr(&mut pkt[..0x10], len as u32, 0, a.seq, a.my, a.remote);
                a.seq = a.seq.wrapping_add(1);
                aud.send(&pkt);
                next_block += Duration::from_millis(20);
                sent += 1;
            }
            if next_block + Duration::from_millis(200) < now {
                next_block = now; // a stalled thread does not owe the radio a burst
            }
        }
        let mut idle = true;
        if let Some(n) = ctl.recv(&mut pc) {
            idle = false;
            let p = &pc[..n];
            let was_ready = c.ready;
            if ctl.common(&mut c, p) {
                if c.ready && !was_ready {
                    // login 0x80: the username and password encoded, the client's name in plain text
                    body.fill(0);
                    auth_block(&mut body, 0x80, 0x00, &mut auth, tokreq, 0);
                    passcode(&cfg.user, &mut body[0x30..0x40]);
                    passcode(&cfg.pass, &mut body[0x40..0x50]);
                    body[0x50..0x5b].copy_from_slice(b"mfsk-portab");
                    ctl.tracked(&mut c, &body[..0x70], 0x80);
                }
            } else {
                match le32(p, 0) {
                    0x60 => {
                        if p.len() >= 0x34 && le32(p, 0x30) == 0xFEFF_FFFF {
                            break Err("login refused (the user name or password)".into());
                        }
                        if p.len() >= 0x20 && le16(p, 0x1a) == tokreq {
                            token = le32(p, 0x1c);
                            body[..0x30].fill(0);
                            auth_block(&mut body, 0x40, 0x02, &mut auth, tokreq, token);
                            body[0x14..0x16].copy_from_slice(&0x0798u16.to_be_bytes());
                            ctl.tracked(&mut c, &body[..0x30], 0x40);
                            t_tok = Instant::now();
                            logged_in = true;
                        }
                    }
                    n if n as usize >= 0x42 + 0x66
                        && (n as usize - 0x42).is_multiple_of(0x66)
                        && !asked
                        && p.len() >= n as usize =>
                    {
                        // the first radio of the capabilities: its name and its MAC (commoncap 0x8010) or GUID go back in the stream request
                        let rr = &p[0x42..0x42 + 0x66];
                        body.fill(0);
                        auth_block(&mut body, 0x90, 0x03, &mut auth, tokreq, token);
                        if le16(rr, 0x07) == 0x8010 {
                            body[0x17..0x19].copy_from_slice(&0x8010u16.to_le_bytes());
                            body[0x1a..0x20].copy_from_slice(&rr[0x0a..0x10]);
                        } else {
                            body[0x10..0x20].copy_from_slice(&rr[0x00..0x10]);
                        }
                        body[0x30..0x50].copy_from_slice(&rr[0x10..0x30]);
                        passcode(&cfg.user, &mut body[0x50..0x60]);
                        // RX and TX on, codec 0x04 (PCM 1ch 16-bit) both ways, 8 000 Hz both ways (BE), our CI-V and audio ports (BE), TX buffer, convert 1
                        body[0x60] = 1;
                        body[0x61] = 1;
                        body[0x62] = 0x04;
                        body[0x63] = 0x04;
                        body[0x64..0x68].copy_from_slice(&8000u32.to_be_bytes());
                        body[0x68..0x6c].copy_from_slice(&8000u32.to_be_bytes());
                        body[0x6c..0x70].copy_from_slice(&(vport as u32).to_be_bytes());
                        body[0x70..0x74].copy_from_slice(&(aport as u32).to_be_bytes());
                        body[0x74..0x78].copy_from_slice(&BUFFER_MS.to_be_bytes());
                        body[0x78] = 1;
                        ctl.tracked(&mut c, &body[..0x80], 0x90);
                        asked = true;
                        civ_addr = rr[0x52];
                    }
                    0x50 if p.len() >= 0x48 => {
                        if le32(p, 0x30) == 0xFFFF_FFFF {
                            break Err("the stream was refused".into());
                        }
                        if p[0x40] == 1 {
                            break Err("the radio disconnected".into());
                        }
                        let ap = be16(p, 0x46);
                        if ap != 0 && aud.to.port() == 0 {
                            aud.to = SocketAddr::new(radio_ip, ap);
                        }
                        let cp = be16(p, 0x42);
                        if cp != 0 && civ.to.port() == 0 {
                            civ.to = SocketAddr::new(radio_ip, cp);
                        }
                    }
                    _ => {}
                }
            }
        }
        if let Some(n) = aud.recv(&mut pa) {
            idle = false;
            let arrival_ns = raw_ns();
            let p = &pa[..n];
            if !(aud.common(&mut a, p) || n < 0x20 || le16(p, 4) == 0x01) {
                // the watchdog counts audio, not the radio's pings (which go on when the audio has stopped)
                t_audio = Instant::now();
                if first_audio {
                    first_audio = false;
                    t_audio_start = Instant::now();
                    health.up.store(true, Ordering::Relaxed);
                }
                // a lost packet: filled with silence (the slot's clock goes on)
                let seq = le16(p, 6);
                if let Some(l) = last_seq {
                    let missed = seq.wrapping_sub(l).wrapping_sub(1);
                    if missed != 0 && missed < 0x8000 {
                        sink.count_lost(missed as u64 * BLOCK as u64);
                        for _ in 0..missed.min(FILL_MAX) {
                            sink.push(vec![0i16; BLOCK]);
                        }
                    }
                }
                last_seq = Some(seq);
                let s: Vec<i16> = p[0x18..]
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|b| i16::from_le_bytes(*b))
                    .collect();
                sink.push(s);
                // the stream's zero in UTC: the smallest `arrival - elapsed` of the last 30 s (the radio's first buffered 1.4 s come in a burst, and the minimum is the settled one)
                clock.arrived(sink.count(), arrival_ns);
            }
        }
        if let Some(n) = civ.recv(&mut pv) {
            idle = false;
            let p = &pv[..n];
            if n == 0x10 && le16(p, 4) == 0x06 {
                v.remote = le32(p, 8); // the CI-V stream's id from its I-am-ready (`icomudpcivdata.cpp` 131-134)
            }
            if !(civ.common(&mut v, p)
                || n <= 0x15
                || le16(p, 4) == 0x01
                || le16(p, 0x11) as usize + 0x15 != n)
            {
                civ_data = true;
                for f in civ_frames(&p[0x15..]) {
                    // the answer to what is on the radio: its command's own reply, or FB / FA
                    if let Some((r, _)) = &current
                        && answers(&r.cmd, &f)
                    {
                        let _ = r.reply.send(f.clone());
                        current = None;
                    }
                }
            }
        }
        if idle {
            std::thread::sleep(Duration::from_millis(2));
        }
    };
    // leaving (icomudphandler.cpp 88-126): the CI-V stream closed and left, the audio stream's disconnect, the token removed, the control's disconnect
    if v.here {
        civ_send(&civ, &mut v, &mut seq_b, civ_addr, PTT_OFF);
        let b = [0xc0, 0x01, 0, (seq_b >> 8) as u8, seq_b as u8, 0x00];
        civ.tracked(&mut v, &b, 0x16);
        civ.control(&v, 0x05, 0);
    }
    if a.here {
        aud.control(&a, 0x05, 0);
    }
    if token != 0 {
        body[..0x30].fill(0);
        auth_block(&mut body, 0x40, 0x01, &mut auth, tokreq, token);
        body[0x14..0x16].copy_from_slice(&0x0798u16.to_be_bytes());
        ctl.tracked(&mut c, &body[..0x30], 0x40);
    }
    if c.here {
        ctl.control(&c, 0x05, 0);
    }
    result
}

/// A CI-V frame to the radio (`FE FE <radio> E0 cmd FD`) in a data packet: 0xC1, the length (LE), `sendSeqB` (BE) (`icomudpcivdata.cpp`).
fn civ_send(civ: &Link, v: &mut Ids, seq_b: &mut u16, radio: u8, cmd: &[u8]) {
    let mut b = vec![0u8; 10 + cmd.len()];
    let n = cmd.len();
    b[0] = 0xc1;
    b[1..3].copy_from_slice(&((n + 5) as u16).to_le_bytes());
    b[3..5].copy_from_slice(&seq_b.to_be_bytes());
    *seq_b = seq_b.wrapping_add(1);
    b[5..9].copy_from_slice(&[0xfe, 0xfe, radio, 0xe0]);
    b[9..9 + n].copy_from_slice(cmd);
    b[9 + n] = 0xfd;
    civ.tracked(v, &b, 0x15 + 5 + n);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mockradio::MockRadio;

    fn up(fake: &MockRadio, user: &str, pass: &str) -> Parts {
        connect(Config::new(&fake.addr.to_string(), user, pass).unwrap()).unwrap()
    }

    fn wait(mut f: impl FnMut() -> bool, secs: u64) -> bool {
        let t = Instant::now();
        while t.elapsed() < Duration::from_secs(secs) {
            if f() {
                return true;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        false
    }

    /// Log in, ask for 8 kHz PCM both ways with the board's ports, and read the radio's audio: the samples as sent, in order.
    #[test]
    fn logs_in_and_reads_the_radios_audio() {
        let f = MockRadio::start("user", "secret");
        let mut p = up(&f, "user", "secret");
        // the audio is only sent once the audio stream is ready: keep offering until it flows
        let tone: Vec<i16> = (0..160).map(|i| (i * 100) as i16).collect();
        let mut got = vec![];
        let mut seq = 0u16;
        assert!(wait(
            || {
                f.send_audio(seq, tone.clone());
                seq += 1;
                got.extend(p.audio_in.read(160, Duration::from_millis(30)));
                got.len() >= 160
            },
            10
        ));
        assert_eq!(
            &got[..160],
            &tone[..],
            "the samples are the radio's, in order"
        );
        assert!(p.health.up.load(Ordering::Relaxed));
        let (codec, _, _) = f.st.lock().unwrap().asked.unwrap();
        assert_eq!(codec, 0x04, "PCM 1ch 16-bit");
    }

    /// A refused login is an error that says so, and no stream is asked for.
    #[test]
    fn a_wrong_password_is_refused_and_says_so() {
        let f = MockRadio::start("user", "secret");
        let p = up(&f, "user", "wrong");
        assert!(
            wait(|| p.health.last.lock().unwrap().contains("refused"), 10),
            "{:?}",
            p.health.last.lock().unwrap()
        );
        assert!(f.st.lock().unwrap().asked.is_none());
        assert!(!p.health.up.load(Ordering::Relaxed));
    }

    /// Packets 2 and 3 never come: the audio keeps its timeline with silence of their length and the loss is counted.
    #[test]
    fn lost_packets_become_silence_and_are_counted() {
        let f = MockRadio::start("user", "secret");
        let mut p = up(&f, "user", "secret");
        let ones = vec![1000i16; 160];
        // the stream is up once a packet is read
        assert!(wait(
            || {
                f.send_audio(0, ones.clone());
                !p.audio_in.read(160, Duration::from_millis(30)).is_empty()
            },
            10
        ));
        std::thread::sleep(Duration::from_millis(300));
        p.audio_in.flush();
        let base = p.audio_in.dropped();
        // 1 follows 0; 2 and 3 are lost; 4 arrives
        f.send_audio(1, ones.clone());
        f.send_audio(4, ones.clone());
        let mut got = vec![];
        assert!(wait(
            || {
                got.extend(p.audio_in.read(160, Duration::from_millis(30)));
                got.len() >= 160 * 4
            },
            10
        ));
        assert_eq!(got.len(), 160 * 4, "{}", got.len());
        assert!(got[..160].iter().all(|&x| x == 1000));
        assert!(
            got[160..480].iter().all(|&x| x == 0),
            "the two lost packets are silence"
        );
        assert!(got[480..].iter().all(|&x| x == 1000));
        assert_eq!(p.audio_in.dropped() - base, 320);
    }

    /// CI-V through the session: the dial is set and read back, PTT is keyed and confirmed, and a radio that holds another frequency is an error.
    #[test]
    fn cat_sets_the_dial_and_keys_the_radio() {
        let f = MockRadio::start("user", "secret");
        let mut p = up(&f, "user", "secret");
        assert!(wait(|| p.cat.dial().is_ok(), 10), "CI-V never answered");
        assert_eq!(p.cat.dial().unwrap(), 7_074_000);
        p.cat.set_dial(14_074_000).unwrap();
        assert_eq!(f.st.lock().unwrap().freq, 14_074_000);
        p.cat.ptt(true).unwrap();
        assert!(f.st.lock().unwrap().ptt);
        p.cat.keepalive().unwrap();
        p.cat.ptt(false).unwrap();
        assert!(!f.st.lock().unwrap().ptt);
        // the first command of a session unkeys (an earlier session may have left it keyed)
        assert_eq!(f.st.lock().unwrap().civ_cmds[0], [0x1c, 0x00, 0x00]);
    }

    /// The transmit audio is streamed all the time (silence between frames): blocks of 160 samples with a rising sequence, and a frame written through `NetOut` arrives intact.
    #[test]
    fn transmit_audio_is_streamed_all_the_time_and_a_frame_arrives_intact() {
        let f = MockRadio::start("user", "secret");
        let mut p = up(&f, "user", "secret");
        // the stream is up once the audio flows
        let ones = vec![1i16; 160];
        let mut seq = 0u16;
        assert!(wait(
            || {
                f.send_audio(seq, ones.clone());
                seq += 1;
                !p.audio_in.read(160, Duration::from_millis(30)).is_empty()
            },
            10
        ));
        let n0 = f.st.lock().unwrap().tx.len();
        let frame: Vec<i16> = (1..=640).map(|i| i as i16).collect();
        let t = Instant::now();
        p.audio_out.write(&frame).unwrap();
        assert!(wait(
            || f.st
                .lock()
                .unwrap()
                .tx
                .iter()
                .flat_map(|(_, s)| s.iter())
                .filter(|&&x| x == 640)
                .count()
                == 1,
            5
        ));
        // paced by the radio's clock, not by the writer: 4 blocks of 20 ms take most of 60 ms to get through the queue
        assert!(
            t.elapsed() >= Duration::from_millis(15),
            "{:?}",
            t.elapsed()
        );
        std::thread::sleep(Duration::from_millis(400));
        let s = f.st.lock().unwrap();
        let tx: Vec<&(u16, Vec<i16>)> = s.tx.iter().skip(n0).collect();
        assert!(
            tx.len() >= 20,
            "silence is streamed between frames: {}",
            tx.len()
        );
        assert!(
            tx.windows(2).all(|w| w[1].0 == w[0].0.wrapping_add(1)),
            "the sequence rises by one"
        );
        let heard: Vec<i16> = tx
            .iter()
            .flat_map(|(_, s)| s.iter().copied())
            .filter(|&x| x != 0)
            .collect();
        assert_eq!(heard, frame, "the frame, whole and in order");
    }
}
