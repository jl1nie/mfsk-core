// SPDX-License-Identifier: GPL-3.0-only
//! The radio's own audio over the network: an Icom radio's network remote (LAN / WLAN; tried with an IC-705), its RX audio asked for as 16-bit mono PCM at
//! 8 kHz, which is the decoder's rate: no IQ, no front end. The CI-V stream reads the radio's frequency and mode at the start (and follows the dial when the
//! radio announces it) and sets them when the host asks (`dial`, `mode`: `config`); nothing is changed on the radio otherwise. No TX audio yet.
//!
//! The protocol as wfview implements it (gitlab.com/eliggett/wfview, commit e2235b27, GPL-3.0; read, not copied): the packet layouts `include/packettypes.h`
//! (the 16-byte header 47-56, token 164-195, status 198-233, login response 236-259, login 262-284, conninfo 287-339, capabilities 344-396), the shared
//! mechanics (ids 17-18, I-am-here / are-you-ready 76-87, the radio's pings echoed 96-110, tracked sequence 435-467) `src/radio/icomudpbase.cpp`, the login,
//! token and stream request `src/radio/icomudphandler.cpp` (sequence 80-88, 255-270, 321-341, 380-404, 438-458, 618-731), the audio `src/radio/icomudpaudio.cpp`
//! (payload at 0x18, 199-229), the username / password encoding `passcode()` `include/icomudpbase.h` 188-213. The host's `icom_rx.py` is the same client,
//! tried first against an IC-705 (2026-12-06: 320-byte packets every 20 ms, 8 000.0 samples a second after the radio's buffered first 1.4 s, jt9 decodes,
//! DT about 0).
//!
//! Memory: the audio socket receives into the buffer the SpyServer's TCP socket uses (one source at a time); everything else of the session (the sockets'
//! metadata and small buffers, the packets in and out, the samples) is taken from the heap when it starts and given back when it ends, about 5 KB, which the IQ
//! receiver (about 15 KB) does not hold then. In the session's future (static, beside core 0's stack) it would have cost core 0 7 KB of its stack, whose measured
//! use (28.9 of 35.4 KB) leaves less. Nothing per packet. The radio's retransmit requests are not answered from a buffer: after the set-up only idles go out tracked, and an idle is what
//! wfview sends for a sequence it no longer holds.

use embassy_net::udp::{PacketMetadata, UdpSocket};
use embassy_net::{IpAddress, IpEndpoint, Ipv4Address};
use embassy_time::{Duration, Instant, Timer};

use crate::gps_edge::{self, EdgeFinder};
use crate::{ft8, info};

/// `passcode()`'s table (`include/icomudpbase.h` 190-199): the characters 32-126 mapped, everything else 0.
const PASSCODE: [u8; 95] = [
    0x47, 0x5d, 0x4c, 0x42, 0x66, 0x20, 0x23, 0x46, 0x4e, 0x57, 0x45, 0x3d, 0x67, 0x76, 0x60, 0x41, 0x62, 0x39, 0x59, 0x2d, 0x68, 0x7e, 0x7c, 0x65, 0x7d, 0x49,
    0x29, 0x72, 0x73, 0x78, 0x21, 0x6e, 0x5a, 0x5e, 0x4a, 0x3e, 0x71, 0x2c, 0x2a, 0x54, 0x3c, 0x3a, 0x63, 0x4f, 0x43, 0x75, 0x27, 0x79, 0x5b, 0x35, 0x70, 0x48,
    0x6b, 0x56, 0x6f, 0x34, 0x32, 0x6c, 0x30, 0x61, 0x6d, 0x7b, 0x2f, 0x4b, 0x64, 0x38, 0x2b, 0x2e, 0x50, 0x40, 0x3f, 0x55, 0x33, 0x37, 0x25, 0x77, 0x24, 0x26,
    0x74, 0x6a, 0x28, 0x53, 0x4d, 0x69, 0x22, 0x5c, 0x44, 0x31, 0x36, 0x58, 0x3b, 0x7a, 0x51, 0x5f, 0x52,
];

/// A username or password as the radio wants it: each of the first 16 characters `c` at `i` becomes `table[c + i]` (wrapped past 126).
fn passcode(s: &str, out: &mut [u8]) {
    for (i, &c) in s.as_bytes().iter().take(16).enumerate() {
        let mut p = c as usize + i;
        if p > 126 {
            p = 32 + p % 127;
        }
        out[i] = if (32..127).contains(&p) { PASSCODE[p - 32] } else { 0 };
    }
}

pub(crate) const USER: &str = match option_env!("ICOM_USER") {
    Some(u) => u,
    None => "",
};
pub(crate) const PASS: &str = match option_env!("ICOM_PASS") {
    Some(p) => p,
    None => "",
};
/// The radio's control port (wfview's default; the CI-V and audio ports come in its status packet).
const CONTROL_PORT: u16 = 50001;
/// The radio's frequency as it last reported it (CI-V 0x03 / 0x00), Hz; 0 unknown. For the log's `FREQ`.
pub static RADIO_HZ: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Lost audio packets filled with silence (the slot goes on); more is a break (the open slot is dropped).
const FILL_MAX: u16 = 25;

fn hdr(b: &mut [u8], len: u32, typ: u16, seq: u16, sent: u32, rcvd: u32) {
    b[0..4].copy_from_slice(&len.to_le_bytes());
    b[4..6].copy_from_slice(&typ.to_le_bytes());
    b[6..8].copy_from_slice(&seq.to_le_bytes());
    b[8..12].copy_from_slice(&sent.to_le_bytes());
    b[12..16].copy_from_slice(&rcvd.to_le_bytes());
}
fn le16(b: &[u8], i: usize) -> u16 {
    u16::from_le_bytes([b[i], b[i + 1]])
}
fn le32(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]])
}
fn be16(b: &[u8], i: usize) -> u16 {
    u16::from_be_bytes([b[i], b[i + 1]])
}

/// One stream's ids and tracked sequence (`icomudpbase.cpp`): `my` from the board's address and the socket's port, `remote` the radio's from its I-am-here.
struct Ids {
    my: u32,
    remote: u32,
    seq: u16,
    here: bool,
    ready: bool,
    /// Our own ping's sequence (`pingSendSeq`), moved on when the radio answers it.
    ping_seq: u16,
    t_ping: Instant,
}
impl Ids {
    fn new(ip: [u8; 4], port: u16) -> Self {
        Self { my: (ip[2] as u32) << 24 | (ip[3] as u32) << 16 | port as u32, remote: 0, seq: 1, here: false, ready: false, ping_seq: 0, t_ping: Instant::from_ticks(0) }
    }
}

async fn control(s: &UdpSocket<'_>, to: IpEndpoint, id: &Ids, typ: u16, seq: u16) {
    let mut b = [0u8; 0x10];
    hdr(&mut b, 0x10, typ, seq, id.my, id.remote);
    let _ = s.send_to(&b, to).await;
}

/// A tracked packet (`len` bytes, `body` from 0x10 on): the stream's sequence in its header.
async fn tracked(s: &UdpSocket<'_>, to: IpEndpoint, id: &mut Ids, body: &[u8], len: usize, buf: &mut [u8]) {
    hdr(&mut buf[..0x10], len as u32, 0, id.seq, id.my, id.remote);
    buf[0x10..len].copy_from_slice(&body[..len - 0x10]);
    id.seq = id.seq.wrapping_add(1);
    let _ = s.send_to(&buf[..len], to).await;
}

/// The radio's control packets every stream answers: I-am-here (answered with are-you-ready, seq 1), I-am-ready, its pings (echoed with reply 1). True if `p` was one.
async fn common(s: &UdpSocket<'_>, to: IpEndpoint, id: &mut Ids, p: &[u8]) -> bool {
    if p.len() < 0x10 {
        return true;
    }
    let (n, typ, seq) = (le32(p, 0), le16(p, 4), le16(p, 6));
    if n == 0x10 && typ == 0x04 {
        id.remote = le32(p, 8);
        id.here = true;
        control(s, to, id, 0x06, 1).await;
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
            let _ = s.send_to(&b, to).await;
        } else if p[0x10] == 1 && seq == id.ping_seq {
            id.ping_seq = id.ping_seq.wrapping_add(1);
        }
        return true;
    }
    false
}

/// Our own ping (`icomudpbase.cpp` 416-432), every 500 ms on the control and the audio stream: without them the IC-705 stopped the audio 90 s in, with the
/// token renewed and its own pings answered (2026-12-06, `icom_rx.py`, twice; 130 s unbroken with them).
async fn ping(s: &UdpSocket<'_>, to: IpEndpoint, id: &mut Ids, now: Instant) {
    if !id.here || now - id.t_ping < Duration::from_millis(500) {
        return;
    }
    let ms = ((ft8::utc_now_ns() / 1_000_000) % 86_400_000) as u32;
    let mut b = [0u8; 0x15];
    hdr(&mut b, 0x15, 0x07, id.ping_seq, id.my, id.remote);
    b[0x11..0x15].copy_from_slice(&ms.to_le_bytes());
    let _ = s.send_to(&b, to).await;
    id.t_ping = now;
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

/// What the report line (`net: ...`) shows for this source.
pub struct Stats {
    pub bytes: usize,
    pub lost: u32,
}

/// One session with the radio: log in, ask for the 8 kHz audio, feed the slotter until the stream stops or the host changes the source or the radio's address
/// (`config::GEN`). `audio_buf` is the audio socket's receive buffer.
pub async fn session(stack: embassy_net::Stack<'static>, radio: [u8; 4], audio_buf: &mut [u8], slotter: &mut crate::rx::Slotter, stats: &mut Stats) {
    if USER.is_empty() {
        info!("icom: no account in the build (ICOM_USER / ICOM_PASS from .icom.env)");
        Timer::after(Duration::from_secs(5)).await;
        return;
    }
    let Some(cfg) = stack.config_v4() else { return };
    let ip = cfg.address.address().octets();
    let r = IpAddress::Ipv4(Ipv4Address::new(radio[0], radio[1], radio[2], radio[3]));
    let gen0 = crate::config::GEN.load(core::sync::atomic::Ordering::Acquire);
    let mut gps = Gps::new();

    use alloc::vec;
    let meta = |n: usize| vec![PacketMetadata::EMPTY; n];
    // the control stream's packets are at most 0xa8 B (the capabilities of one radio); 48 audio packets (about 1 s) may wait while core 0 decodes at the emit
    let (mut crm, mut ctm, mut crb, mut ctb) = (meta(8), meta(4), vec![0u8; 512], vec![0u8; 256]);
    let mut ctl = UdpSocket::new(stack, &mut crm, &mut crb, &mut ctm, &mut ctb);
    // the TX audio: a 0x158-byte packet every 20 ms (`tx.rs`), a few may wait
    let (mut arm, mut atm, mut atb) = (meta(48), meta(6), vec![0u8; 6 * 0x160]);
    let mut aud = UdpSocket::new(stack, &mut arm, audio_buf, &mut atm, &mut atb);
    // the CI-V stream (`icomudpcivdata.cpp`): its answers and the radio's announcements are short frames
    let (mut vrm, mut vtm, mut vrb, mut vtb) = (meta(4), meta(4), vec![0u8; 512], vec![0u8; 256]);
    let mut civ = UdpSocket::new(stack, &mut vrm, &mut vrb, &mut vtm, &mut vtb);
    if ctl.bind(0).is_err() || aud.bind(0).is_err() || civ.bind(0).is_err() {
        info!("icom: no socket");
        return;
    }
    let (cport, aport, vport) = (ctl.endpoint().port, aud.endpoint().port, civ.endpoint().port);
    let to_ctl = IpEndpoint::new(r, CONTROL_PORT);
    let mut to_aud = IpEndpoint::new(r, 0);
    let mut c = Ids::new(ip, cport);
    let mut a = Ids::new(ip, aport);
    let mut v = Ids::new(ip, vport);
    let mut to_civ = IpEndpoint::new(r, 0);
    // CI-V: `sendSeqB` (big endian at 0x13 of the open and data packets), opened (data has come back), the open's last send, the commands waiting, what was set
    let mut seq_b: u16 = 0;
    // the radio's CI-V address, from its capabilities (0xA4 for an IC-705)
    let mut civ_addr: u8 = 0xa4;
    let (mut civ_data, mut t_open, mut t_vidle) = (false, Instant::from_ticks(0), Instant::now());
    let mut queue: heapless_q::Q = heapless_q::Q::new();
    let (mut set_dial, mut set_mode): (Option<u32>, Option<crate::config::Mode>) = (None, None);
    let mut pv = vec![0u8; 512];
    let mut auth: u16 = 0x30;
    let tokreq: u16 = (Instant::now().as_micros() as u16) | 1;
    let mut token: u32 = 0;
    let mut asked = false;
    let mut out = [0u8; 0x90];
    let mut body = [0u8; 0x80];
    let (mut pc, mut pa) = (vec![0u8; 1024], vec![0u8; 1024]);
    let (mut t_ayt, mut t_idle, mut t_tok) = (Instant::from_ticks(0), Instant::now(), Instant::now());
    let t_start = Instant::now();
    let mut t_rep = Instant::now();
    let mut logged_in = false;
    // the audio: its sample count, the outer sequence of the last packet, the anchor (the UTC of sample 0: the smallest arrival - elapsed over 30 s)
    let mut k: u64 = 0;
    let mut last_seq: Option<u16> = None;
    let mut est = mfsk_core::slotgrid::AnchorEstimate::new(8_000, 30.0);
    let mut audio = vec![0f32; 256];
    let mut first_audio = true;
    let mut tx = crate::tx::Tx::new();
    let mut pkt = [0u8; 0x18 + 2 * crate::tx::BLOCK];
    let mut t_audio = Instant::now();
    let mut t_audio_start = Instant::now();
    // the radio's CI-V answers so far (each FB): the transmitter keys only on a CI-V that answers, and checks its PTT was answered
    let mut civ_oks: u32 = 0;
    info!("icom: connecting to {}.{}.{}.{} from port {}", radio[0], radio[1], radio[2], radio[3], cport);
    loop {
        if crate::config::GEN.load(core::sync::atomic::Ordering::Acquire) != gen0 {
            let cf = crate::config::get();
            if cf.source != crate::config::Source::Icom || cf.icom != radio {
                info!("icom: the source or the radio changed: leaving");
                break;
            }
        }
        let now = Instant::now();
        if !logged_in && now - t_start > Duration::from_secs(30) {
            info!("icom: no answer in 30 s");
            break;
        }
        // logged in and asked for the audio, but none in 45 s: the radio still holds an earlier session (a board reset mid-session leaves one: 2026-12-06, after
        // a flash the new session logged in and waited for ever); leave and try again until the radio has dropped it
        if logged_in && first_audio && now - t_start > Duration::from_secs(45) {
            info!("icom: logged in but no audio in 45 s (the radio busy with an earlier session?): trying again");
            break;
        }
        if !c.here && now - t_ayt > Duration::from_millis(500) {
            control(&ctl, to_ctl, &c, 0x03, 0).await;
            t_ayt = now;
        }
        if to_aud.port != 0 && !a.here && now - t_ayt > Duration::from_millis(500) {
            control(&aud, to_aud, &a, 0x03, 0).await;
            t_ayt = now;
        }
        if to_civ.port != 0 && !v.here && now - t_ayt > Duration::from_millis(400) {
            control(&civ, to_civ, &v, 0x03, 0).await;
        }
        if v.ready {
            // open (magic 0x04) every 100 ms until CI-V data comes back (`icomudpcivdata.cpp` 85-105, 131-140); the radio's values read once it is open
            if !civ_data && now - t_open > Duration::from_millis(100) {
                if t_open == Instant::from_ticks(0) {
                    // never keyed by an earlier session that ended mid-frame
                    queue.push(crate::tx::PTT_OFF);
                    queue.push(&[0x03]);
                    queue.push(&[0x04]);
                    queue.push(&[0x1a, 0x06]);
                }
                let b = [0xc0, 0x01, 0, (seq_b >> 8) as u8, seq_b as u8, 0x04];
                seq_b = seq_b.wrapping_add(1);
                tracked(&civ, to_civ, &mut v, &b, 0x16, &mut out).await;
                t_open = now;
            }
            // what the host asked for, once, when it changes
            let cf = crate::config::get();
            if cf.dial_set && set_dial != Some(cf.dial) {
                let mut f = [0x05, 0, 0, 0, 0, 0];
                let mut hz = cf.dial;
                for x in f[1..].iter_mut() {
                    *x = ((hz / 10 % 10) << 4 | hz % 10) as u8;
                    hz /= 100;
                }
                queue.push(&f);
                set_dial = Some(cf.dial);
                info!("icom: tuning the radio to {} Hz", cf.dial);
            }
            if let Some(m) = cf.mode
                && set_mode != Some(m)
            {
                queue.push(&[0x06, m.code, 0x01]);
                queue.push(&[0x1a, 0x06, m.data as u8, if m.data { 0x01 } else { 0x00 }]);
                set_mode = Some(m);
                info!("icom: setting the radio to {}{}", crate::config::Mode::name(m.code), if m.data { "-d" } else { "" });
            }
            // the commands go once an open has been sent: the radio sends nothing of its own after the open, so its answer to a command is what tells the stream
            // is open (2026-12-06: gated on that answer, nothing was ever sent)
            if t_open != Instant::from_ticks(0)
                && let Some(cmd) = queue.pop()
            {
                civ_send(&civ, to_civ, &mut v, &mut seq_b, civ_addr, cmd, &mut out).await;
            }
            // the radio's GPS clock: a window of requests until its second ticks (not while a command waits: the window is 3 s at most)
            if civ_data {
                if gps.start.is_none() && gps.due(now) {
                    gps.start = Some(now);
                    gps.finder.reset();
                }
                if let Some(t0) = gps.start {
                    if now - t0 > Duration::from_secs(3) {
                        info!("icom: no GPS tick from the radio in 3 s: the clock is left as it is");
                        gps.start = None;
                        gps.last_end = Some(now);
                    } else if now.as_micros() as i64 - gps.sent_us >= 25_000 {
                        gps.sent_us = now.as_micros() as i64;
                        civ_send(&civ, to_civ, &mut v, &mut seq_b, civ_addr, &[0x23, 0x00], &mut out).await;
                    }
                }
            }
            if now - t_vidle > Duration::from_millis(100) {
                tracked(&civ, to_civ, &mut v, &[], 0x10, &mut out).await;
                t_vidle = now;
            }
            ping(&civ, to_civ, &mut v, now).await;
        }
        ping(&ctl, to_ctl, &mut c, now).await;
        if to_aud.port != 0 {
            ping(&aud, to_aud, &mut a, now).await;
        }
        // the audio came but the CI-V has not answered in 15 s: the radio gave this session its audio and kept the CI-V with an earlier one (2026-12-06: after
        // a board reset, the audio streamed, nothing on the CI-V, and the PTT never reached the radio); without the CI-V nothing can be keyed: try again
        if !first_audio && !civ_data && now - t_audio_start > Duration::from_secs(15) {
            info!("icom: the audio but no CI-V answer in 15 s (the radio holds it for an earlier session?): trying again");
            break;
        }
        // the stream stopped (no audio for 5 s): leave, and the caller makes a new session
        if !first_audio && now - t_audio > Duration::from_secs(5) {
            info!("icom: no audio for 5 s: reconnecting");
            break;
        }
        // an idle every 100 ms on the control stream (tracked), the token renewed every 60 s
        if c.ready && now - t_idle > Duration::from_millis(100) {
            tracked(&ctl, to_ctl, &mut c, &[], 0x10, &mut out).await;
            t_idle = now;
        }
        if token != 0 && now - t_tok > Duration::from_secs(60) {
            body[..0x30].fill(0);
            auth_block(&mut body, 0x40, 0x05, &mut auth, tokreq, token);
            body[0x14..0x16].copy_from_slice(&0x0798u16.to_be_bytes());
            tracked(&ctl, to_ctl, &mut c, &body[..0x30], 0x40, &mut out).await;
            t_tok = now;
        }
        // the transmit side: its CI-V (PTT, meters) through the queue, its audio every 20 ms once the radio's audio stream is up
        let now_ns = ft8::utc_now_ns();
        if let Some(cmd) = tx.civ(now_ns, civ_data, civ_oks) {
            queue.push(cmd);
        }
        if !first_audio && a.here {
            loop {
                // the samples in a block of their own: not held across the send's await, so not in the session's future (core 0's stack, `qso.rs` `ST`)
                {
                    let mut pcm = [0i16; crate::tx::BLOCK];
                    if !tx.next_block(now_ns, &mut pcm) {
                        break;
                    }
                    // ident 0x0080 (0x9781 only for a 0xA0-byte payload), the packet's sequence (BE), 0, the length (BE), the samples (LE)
                    let b = &mut pkt[0x10..];
                    b[0..2].copy_from_slice(&0x0080u16.to_le_bytes());
                    b[2..4].copy_from_slice(&tx.aseq.to_be_bytes());
                    b[4..6].fill(0);
                    b[6..8].copy_from_slice(&((2 * crate::tx::BLOCK) as u16).to_be_bytes());
                    for (i, x) in pcm.iter().enumerate() {
                        b[8 + 2 * i..10 + 2 * i].copy_from_slice(&x.to_le_bytes());
                    }
                }
                tx.aseq = tx.aseq.wrapping_add(1);
                // a tracked packet built in place (no copy of the body)
                let len = 0x18 + 2 * crate::tx::BLOCK;
                hdr(&mut pkt[..0x10], len as u32, 0, a.seq, a.my, a.remote);
                a.seq = a.seq.wrapping_add(1);
                let _ = aud.send_to(&pkt[..len], to_aud).await;
            }
        }
        let got = embassy_futures::select::select4(ctl.recv_from(&mut pc), aud.recv_from(&mut pa), civ.recv_from(&mut pv), Timer::after(Duration::from_millis(20))).await;
        match got {
            embassy_futures::select::Either4::First(Ok((n, _))) => {
                let p = &pc[..n];
                let was_ready = c.ready;
                if common(&ctl, to_ctl, &mut c, p).await {
                    if c.ready && !was_ready {
                        // login 0x80: the username and password encoded, the client's name in plain text
                        body.fill(0);
                        auth_block(&mut body, 0x80, 0x00, &mut auth, tokreq, 0);
                        passcode(USER, &mut body[0x30..0x40]);
                        passcode(PASS, &mut body[0x40..0x50]);
                        body[0x50..0x59].copy_from_slice(b"mfsk-pico");
                        tracked(&ctl, to_ctl, &mut c, &body[..0x70], 0x80, &mut out).await;
                        info!("icom: logging in");
                    }
                    continue;
                }
                match le32(p, 0) {
                    0x60 => {
                        if le32(p, 0x30) == 0xFEFF_FFFF {
                            info!("icom: login refused (the user name or password)");
                            Timer::after(Duration::from_secs(10)).await;
                            break;
                        }
                        if le16(p, 0x1a) == tokreq {
                            token = le32(p, 0x1c);
                            body[..0x30].fill(0);
                            auth_block(&mut body, 0x40, 0x02, &mut auth, tokreq, token);
                            body[0x14..0x16].copy_from_slice(&0x0798u16.to_be_bytes());
                            tracked(&ctl, to_ctl, &mut c, &body[..0x30], 0x40, &mut out).await;
                            t_tok = Instant::now();
                            logged_in = true;
                            info!("icom: logged in");
                        }
                    }
                    n if n >= 0x42 + 0x66 && (n - 0x42) % 0x66 == 0 && !asked => {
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
                        passcode(USER, &mut body[0x50..0x60]);
                        // RX and TX on, codec 0x04 (PCM 1ch 16-bit) both ways, 8 000 Hz both ways (BE), the board's CI-V and audio ports (BE), TX buffer 150 ms,
                        // convert 1. TX on whether or not the operator transmits: its audio is streamed all the time (`tx.rs`), as wfview does
                        body[0x60] = 1;
                        body[0x61] = 1;
                        body[0x62] = 0x04;
                        body[0x63] = 0x04;
                        body[0x64..0x68].copy_from_slice(&8000u32.to_be_bytes());
                        body[0x68..0x6c].copy_from_slice(&8000u32.to_be_bytes());
                        body[0x6c..0x70].copy_from_slice(&(vport as u32).to_be_bytes());
                        body[0x70..0x74].copy_from_slice(&(aport as u32).to_be_bytes());
                        body[0x74..0x78].copy_from_slice(&crate::tx::BUFFER_MS.to_be_bytes());
                        body[0x78] = 1;
                        tracked(&ctl, to_ctl, &mut c, &body[..0x80], 0x90, &mut out).await;
                        asked = true;
                        civ_addr = rr[0x52];
                        let name = &rr[0x10..0x30];
                        let name = core::str::from_utf8(&name[..name.iter().position(|&x| x == 0).unwrap_or(32)]).unwrap_or("?");
                        info!("icom: radio {}, CI-V {:#04x}; asking for 8 kHz PCM", name, rr[0x52]);
                    }
                    0x50 => {
                        let err = le32(p, 0x30);
                        if err == 0xFFFF_FFFF {
                            info!("icom: the stream was refused");
                            break;
                        }
                        if p[0x40] == 1 {
                            info!("icom: the radio disconnected");
                            break;
                        }
                        let port = be16(p, 0x46);
                        if port != 0 && to_aud.port == 0 {
                            to_aud = IpEndpoint::new(r, port);
                            info!("icom: audio from port {}", port);
                        }
                        let cport = be16(p, 0x42);
                        if cport != 0 && to_civ.port == 0 {
                            to_civ = IpEndpoint::new(r, cport);
                        }
                    }
                    _ => {}
                }
            }
            embassy_futures::select::Either4::Second(Ok((n, _))) => {
                let arrival = ft8::utc_now_ns();
                let p = &pa[..n];
                if common(&aud, to_aud, &mut a, p).await || n < 0x20 || le16(p, 4) == 0x01 {
                    continue;
                }
                // the watchdog counts audio, not the radio's pings (which go on when the audio has stopped)
                t_audio = Instant::now();
                if first_audio {
                    info!("streaming (icom, 8 kHz PCM)");
                    first_audio = false;
                    t_audio_start = Instant::now();
                    slotter.new_stream(true);
                }
                stats.bytes += n;
                // a lost packet: filled with silence when short (the slot goes on), a break when long
                let seq = le16(p, 6);
                if let Some(l) = last_seq {
                    let missed = seq.wrapping_sub(l).wrapping_sub(1);
                    if missed != 0 && missed < 0x8000 {
                        stats.lost += missed as u32;
                        if missed <= FILL_MAX {
                            audio[..160].fill(0.0);
                            for _ in 0..missed {
                                feed(slotter, &mut est, &mut k, &audio[..160], arrival);
                            }
                        } else {
                            k += missed as u64 * 160;
                        }
                    }
                }
                last_seq = Some(seq);
                // the payload's samples (16-bit, little endian), 256 at a time
                for chunk in p[0x18..].chunks(2 * 256) {
                    let m = chunk.len() / 2;
                    for (i, v) in audio[..m].iter_mut().enumerate() {
                        *v = i16::from_le_bytes([chunk[2 * i], chunk[2 * i + 1]]) as f32;
                    }
                    feed(slotter, &mut est, &mut k, &audio[..m], arrival);
                }
            }
            embassy_futures::select::Either4::Third(Ok((n, _))) => {
                let p = &pv[..n];
                if n == 0x10 && le16(p, 4) == 0x06 {
                    v.remote = le32(p, 8); // the CI-V stream's id from its I-am-ready (`icomudpcivdata.cpp` 131-134)
                }
                if common(&civ, to_civ, &mut v, p).await || n <= 0x15 || le16(p, 4) == 0x01 || le16(p, 0x11) as usize + 0x15 != n {
                    continue;
                }
                civ_data = true;
                civ_oks += civ_frames(&p[0x15..], &mut gps, Instant::now().as_micros() as i64);
            }
            _ => {}
        }
        slotter.poll();
        if now - t_rep >= Duration::from_secs(15) {
            crate::report(stats.bytes / 15, stats.lost, slotter);
            stats.bytes = 0;
            t_rep = now;
        }
    }
    // leaving (icomudphandler.cpp 88-126): the CI-V stream closed (magic 0x00) and left, the audio stream's disconnect, the token removed, the control's disconnect
    if v.here && tx.keyed {
        civ_send(&civ, to_civ, &mut v, &mut seq_b, civ_addr, crate::tx::PTT_OFF, &mut out).await;
        info!("tx: PTT off (the session ends)");
    }
    if v.here {
        let b = [0xc0, 0x01, 0, (seq_b >> 8) as u8, seq_b as u8, 0x00];
        tracked(&civ, to_civ, &mut v, &b, 0x16, &mut out).await;
        control(&civ, to_civ, &v, 0x05, 0).await;
    }
    if a.here {
        control(&aud, to_aud, &a, 0x05, 0).await;
    }
    if token != 0 {
        body[..0x30].fill(0);
        auth_block(&mut body, 0x40, 0x01, &mut auth, tokreq, token);
        body[0x14..0x16].copy_from_slice(&0x0798u16.to_be_bytes());
        tracked(&ctl, to_ctl, &mut c, &body[..0x30], 0x40, &mut out).await;
    }
    if c.here {
        control(&ctl, to_ctl, &c, 0x05, 0).await;
    }
    Timer::after(Duration::from_millis(200)).await;
}

/// A CI-V frame to the radio (`FE FE <radio> E0 cmd FD`) in a data packet: 0xC1, the length (LE), `sendSeqB` (BE) (`icomudpcivdata.cpp`).
async fn civ_send(civ: &UdpSocket<'_>, to: IpEndpoint, v: &mut Ids, seq_b: &mut u16, radio: u8, cmd: &[u8], out: &mut [u8]) {
    let mut b = [0u8; 0x40];
    let n = cmd.len();
    b[0] = 0xc1;
    b[1..3].copy_from_slice(&((n + 5) as u16).to_le_bytes());
    b[3..5].copy_from_slice(&seq_b.to_be_bytes());
    *seq_b = seq_b.wrapping_add(1);
    b[5..9].copy_from_slice(&[0xfe, 0xfe, radio, 0xe0]);
    b[9..9 + n].copy_from_slice(cmd);
    b[9 + n] = 0xfd;
    tracked(civ, to, v, &b[..10 + n], 0x15 + 5 + n, out).await;
}

/// `samples` of audio to the slotter as indices `k..`, the anchor from their arrival (the radio's first 1.4 s come in a burst: their `arrival - elapsed` falls
/// until the stream settles, and the 30 s minimum takes the settled one).
fn feed(slotter: &mut crate::rx::Slotter, est: &mut mfsk_core::slotgrid::AnchorEstimate, k: &mut u64, samples: &[f32], arrival: i64) {
    let n = *k + samples.len() as u64;
    let best = est.push_elapsed(n, (n as i64) * 125_000, arrival);
    slotter.push(*k, samples, (n >= 16_000).then_some(best));
    *k = n;
}

/// Setting the clock from the radio's GPS (`23 00`), for a summit with no SNTP: ask every 25 ms for up to 3 s until its second ticks over
/// ([`gps_edge`], the same method as the CoreS3's `civ_usb.rs`). Built, not run on a board or a radio.
struct Gps {
    finder: EdgeFinder,
    /// when the last `23 00` went out (Instant us), and when this window began
    sent_us: i64,
    start: Option<Instant>,
    /// the end of the last window, and the offset this wrote (`UTC_OFF_NS`: SNTP's later value is not taken back)
    last_end: Option<Instant>,
    wrote: i64,
}

impl Gps {
    const fn new() -> Self {
        Self { finder: EdgeFinder::new(), sent_us: 0, start: None, last_end: None, wrote: 0 }
    }

    /// Whether a window should be open now: no clock yet (no SNTP) or one this set, a retry every 10 s, a re-sync every 10 min
    fn due(&self, now: Instant) -> bool {
        let off = ft8::UTC_OFF_NS.load(core::sync::atomic::Ordering::Relaxed);
        if off != 0 && off != self.wrote {
            return false; // SNTP's
        }
        match self.last_end {
            None => true,
            Some(t) => now - t >= Duration::from_secs(if off == 0 { 10 } else { 600 }),
        }
    }

    /// A `23 00` reply that carries a date, arrived at `arrival_us` (Instant).
    fn reply(&mut self, secs: i64, arrival_us: i64) {
        let mid = (self.sent_us + arrival_us) / 2;
        let Some(fix) = self.finder.feed(mid, secs) else { return };
        self.finder.reset();
        self.start = None;
        self.last_end = Some(Instant::now());
        let utc_us = fix.utc_us_at(arrival_us);
        let off = ft8::UTC_OFF_NS.load(core::sync::atomic::Ordering::Relaxed);
        let before = (off != 0).then(|| arrival_us + off / 1_000);
        if !gps_edge::step_worth_taking(before, utc_us, off != 0) {
            info!("icom: the radio's GPS second {} (+-{} us): the clock is right, not stepped", secs, fix.err_us / 2);
            return;
        }
        self.wrote = (utc_us - arrival_us) * 1_000;
        ft8::UTC_OFF_NS.store(self.wrote, core::sync::atomic::Ordering::Relaxed);
        info!("icom: clock set from the radio's GPS: second {} on its tick, +-{} us (was {} us off)", secs, fix.err_us / 2, before.map(|b| utc_us - b).unwrap_or(0));
    }
}

/// The radio's CI-V frames to this controller (`FE FE E0 <radio> <command> ... FD`): its frequency (0x03, or 0x00 when the dial moves), its mode (0x04 / 0x01), the
/// data mode (0x1A 06), and the answers to settings (FB OK, FA refused), each as a report line.
fn civ_frames(mut d: &[u8], gps: &mut Gps, arrival_us: i64) -> u32 {
    let mut oks = 0;
    while let Some(a) = d.windows(2).position(|w| w == [0xfe, 0xfe]) {
        let Some(e) = d[a..].iter().position(|&x| x == 0xfd) else { return oks };
        let full = &d[a..a + e + 1];
        let f = &d[a + 2..a + e];
        d = &d[a + e + 1..];
        if f.len() < 3 || f[0] != 0xe0 {
            continue;
        }
        match f[2] {
            0x00 | 0x03 if f.len() >= 8 => {
                let hz = f[3..8].iter().rev().fold(0u32, |acc, &x| acc * 100 + (x >> 4) as u32 * 10 + (x & 0xf) as u32);
                info!("radio: {} Hz", hz);
                RADIO_HZ.store(hz, core::sync::atomic::Ordering::Relaxed);
            }
            0x01 | 0x04 if f.len() >= 4 => info!("radio: mode {}", crate::config::Mode::name(f[3])),
            0x1a if f.len() >= 5 && f[3] == 0x06 => info!("radio: data mode {}", if f[4] != 0 { "on" } else { "off" }),
            // the meters (0-255 as four BCD digits): the ALC and the power while keyed
            0x15 if f.len() >= 6 && (f[3] == 0x13 || f[3] == 0x11) => {
                let v = (f[4] >> 4) as u32 * 1000 + (f[4] & 15) as u32 * 100 + (f[5] >> 4) as u32 * 10 + (f[5] & 15) as u32;
                info!("radio: {} {}", if f[3] == 0x13 { "ALC" } else { "Po" }, v);
            }
            0xfb => {
                oks += 1;
                info!("radio: OK");
            }
            0xfa => info!("radio: refused"),
            // the radio's own UTC (a reply without a date, no fix, is not one)
            0x23 => match gps_edge::gps_utc_of(full) {
                Some(secs) => gps.reply(secs, arrival_us),
                None => info!("radio: GPS reply without a date"),
            },
            _ => {}
        }
    }
    oks
}

mod heapless_q {
    /// A few CI-V commands waiting to be sent (at most 8 of 12 bytes): no heap.
    pub struct Q {
        c: [([u8; 12], u8); 8],
        head: usize,
        n: usize,
    }
    impl Q {
        pub fn new() -> Self {
            Self { c: [([0; 12], 0); 8], head: 0, n: 0 }
        }
        pub fn push(&mut self, cmd: &[u8]) {
            if self.n == 8 || cmd.len() > 12 {
                return;
            }
            let i = (self.head + self.n) % 8;
            self.c[i].0[..cmd.len()].copy_from_slice(cmd);
            self.c[i].1 = cmd.len() as u8;
            self.n += 1;
        }
        pub fn pop(&mut self) -> Option<&[u8]> {
            if self.n == 0 {
                return None;
            }
            let i = self.head;
            self.head = (self.head + 1) % 8;
            self.n -= 1;
            Some(&self.c[i].0[..self.c[i].1 as usize])
        }
    }
}
