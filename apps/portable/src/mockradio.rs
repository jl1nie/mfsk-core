// SPDX-License-Identifier: GPL-3.0-only
//! A mock IC-705: the radio's side of its network remote ([`MockRadio`], the protocol `icomnet` and the Pico's `icom.rs` speak, on 127.0.0.1) and of its USB cable ([`MockUsb`]: a serial
//! port that speaks CI-V, and stand-ins for `arecord` and `aplay`), so a whole activation can be run over either path with no radio.
//!
//! What stands behind it is a **world** (an [`Air`]): a recording ([`crate::air::WavAir`]), a simulated far station ([`crate::air::SimAir`]) or many ([`crate::air::Crowd`]). The mock
//! plays the radio's part ([`Rig`]) in real time against the UTC clock (its own: [`Options::skew_ms`] sets the machine it runs on wrong):
//! - **Receive**: the world's slot audio in blocks of 20 ms, each at its UTC place: a client that anchors the slot on its boundary reads the signal where the recording has it. On the
//!   network the radio's first buffered 1.4 s come as a burst, as the IC-705's did. The slot in progress when the mock starts is silence (the world is asked for whole slots only).
//! - **Transmit**: our audio is placed where the radio would play it (network: the first packet's arrival + the stream request's TX buffer, 150 ms, then 20 ms a packet; USB: where the
//!   stand-in for `aplay` says its buffer comes out), gated by the PTT the CI-V set, and **decoded by the library** at PTT off. The text, if any, is what the far station hears
//!   (`Air::transmitted`), so a frame sent too early, too late, with the wrong tones or without the PTT is a frame nobody answers. The decode's DT is kept: the check of our transmit
//!   timing.
//! - **Faults**: lost packets, a link that goes down and comes back ([`MockRadio::set_link`]), a radio that still holds the last session ([`Options::hold_ms`]), a cable that is pulled
//!   ([`MockUsb::pull`]).
//!
//! Written from `icom.rs`'s reading of the protocol, as `icomnet` was: the same reading on both sides. It shows the client's plumbing and timing, not that an IC-705 agrees.

use crate::air::{Air, Proto, Rng};
use crate::icomnet::{be16, hdr, le16, le32, passcode};
use mfsk_app_shared_hosttest::civ_frame;
use mfsk_serve::Stream;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const RADIO_ID: u32 = 0x1111;
/// The radio's TX buffer, as the stream request asks for it (`icomnet::BUFFER_MS`).
const TX_BUFFER_MS: f64 = 150.0;
/// The radio's burst of buffered audio at the start of a stream (IC-705, 2026-12-06: the first 1.4 s).
const BURST_PACKETS: u32 = 70;
/// Without the client's pings the radio stops the audio (IC-705, 2026-12-06: after 90 s, twice).
const NO_PING: Duration = Duration::from_secs(90);

/// A transmission as the mock heard it on the air.
#[derive(Clone, Debug)]
pub struct TxHeard {
    pub slot_ms: i64,
    /// The decoded message, if the library decoded one from what the radio would have sent out.
    pub text: Option<String>,
    /// Its DT, seconds against the slot's nominal start of the frame (0.5 s into an FT8 slot).
    pub dt: Option<f32>,
    /// How long the radio was keyed, s.
    pub keyed_s: f32,
}

/// What the mock saw and holds.
#[derive(Default)]
pub struct MockState {
    pub freq: u32,
    pub ptt: bool,
    /// The TX audio packets as they arrived: (sequence BE, samples). Only of a radio with no world behind it.
    pub tx: Vec<(u16, Vec<i16>)>,
    /// The stream request's codec byte and the client's CI-V and audio ports.
    pub asked: Option<(u8, u32, u32)>,
    pub logins: u32,
    pub civ_cmds: Vec<Vec<u8>>,
    /// Where our transmit audio did not follow on from the block before while the radio was keyed: (true UTC, ms; how far off, ms). USB only: the sound card's underruns.
    pub tx_gaps: Vec<(f64, f64)>,
    /// Every transmission decoded at its PTT off.
    pub heard: Vec<TxHeard>,
    /// Slots the world made.
    pub rx_slots: Vec<i64>,
    /// `23 00` answers with no date (a radio with no fix).
    pub gps_no_fix: bool,
    /// The radio's GPS clock runs this far behind true UTC (a receiver's NMEA latency), ms.
    pub gps_lag_ms: i64,
}

/// The radio's RF side: a world and the protocol's slot length.
pub struct World {
    pub air: Box<dyn Air>,
    pub proto: Proto,
}

/// How a mock is started.
#[derive(Clone)]
pub struct Options {
    /// The control socket's address (a radio's is `:50001`); the audio and CI-V sockets are on the same address, any port.
    pub bind: String,
    /// True UTC less this machine's clock, ms: the machine is this much slow. The world, the slots and the GPS time are true.
    pub skew_ms: i64,
    /// After a client that vanished the radio holds its session this long; a login meanwhile gets no stream.
    pub hold_ms: u64,
    /// The seed of the lost packets.
    pub seed: u64,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            bind: "127.0.0.1:0".into(),
            skew_ms: 0,
            hold_ms: 0,
            seed: 1,
        }
    }
}

/// The network's faults, as set now.
#[derive(Default)]
struct Faults {
    /// Packets lost in each direction, per million.
    loss: AtomicU32,
    down: AtomicBool,
}

pub struct MockRadio {
    pub st: Arc<Mutex<MockState>>,
    pub addr: SocketAddr,
    inject: Sender<(u16, Vec<i16>)>,
    faults: Arc<Faults>,
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

fn pkt(len: usize, typ: u16, seq: u16) -> Vec<u8> {
    let mut b = vec![0u8; len];
    hdr(&mut b, len as u32, typ, seq, RADIO_ID, 0x2222);
    b
}

/// This machine's clock, ms.
fn machine_ms() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64() * 1000.0)
}

/// What the radio put on the air between `on` and `off` (UTC ms), from the blocks as they were played, placed in the slot at `slot_ms`; decoded as a slot is.
fn decode_tx(pkts: &[(f64, Vec<i16>)], on: f64, off: f64, slot_ms: i64, proto: Proto) -> TxHeard {
    let n = proto.slot_samples();
    let mut buf = vec![0i16; n];
    for (start, s) in pkts {
        for (j, &x) in s.iter().enumerate() {
            let t = start + j as f64 / 8.0;
            if t >= on && t <= off && t >= slot_ms as f64 {
                let i = ((t - slot_ms as f64) * 8.0) as usize;
                if i < n {
                    buf[i] = x;
                }
            }
        }
    }
    let peak = buf.iter().map(|&s| (s as i32).abs()).max().unwrap_or(0);
    let mut heard = TxHeard {
        slot_ms,
        text: None,
        dt: None,
        keyed_s: ((off - on) / 1000.0) as f32,
    };
    if peak == 0 {
        return heard;
    }
    let mut st = Stream::spawn();
    if st.open(peak, proto == Proto::Ft4, false, None).is_err() {
        return heard;
    }
    for c in buf.chunks(800) {
        if st.feed(c.to_vec()).is_err() {
            return heard;
        }
    }
    if let Ok(step) = st.finish()
        && let Some(r) = step.rows.first()
    {
        heard.text = Some(r.text.split_whitespace().collect::<Vec<_>>().join(" "));
        heard.dt = Some(r.dt_sec);
    }
    heard
}

/// The radio itself, whichever link it is on: its dial, its key, its GPS clock, what its receiver hears of the world and what its transmitter puts there.
struct Rig {
    st: Arc<Mutex<MockState>>,
    world: Option<World>,
    skew_ms: i64,
    /// The first slot the world makes whole.
    first_full: i64,
    /// The slot that is running and the one before (its last block is handed out after its end).
    slots: [Option<(i64, Vec<i16>)>; 2],
    txq: Vec<(f64, Vec<i16>)>,
    ptt_on: f64,
    pending: Vec<(i64, JoinHandle<TxHeard>)>,
}

impl Rig {
    fn new(st: Arc<Mutex<MockState>>, mut world: Option<World>, skew_ms: i64) -> Self {
        let mut first_full = 0;
        if let Some(w) = &mut world {
            // the world runs the protocol the mock streams slots of
            let _ = w.air.set_proto(w.proto);
            let p = w.proto.timing().period_ms;
            first_full = (machine_ms() as i64 + skew_ms).div_euclid(p) * p + p;
        }
        Self {
            st,
            world,
            skew_ms,
            first_full,
            slots: [None, None],
            txq: vec![],
            ptt_on: 0.0,
            pending: vec![],
        }
    }

    /// True UTC, ms.
    fn now(&self) -> f64 {
        machine_ms() + self.skew_ms as f64
    }

    /// A CI-V command (after `FE FE <radio> E0`, before `FD`) and its answer.
    fn civ(&mut self, cmd: &[u8]) -> Vec<u8> {
        let now = self.now();
        let mut s = self.st.lock().unwrap();
        if s.civ_cmds.len() >= 200_000 {
            s.civ_cmds.drain(..100_000);
        }
        s.civ_cmds.push(cmd.to_vec());
        match cmd {
            [0x03] => {
                let mut r = vec![0x03];
                r.extend_from_slice(&civ_frame::freq_to_bcd_le(s.freq));
                r
            }
            [0x05, rest @ ..] => {
                s.freq = civ_frame::bcd_le_to_freq(rest).unwrap();
                vec![0xfb]
            }
            [0x1c, 0x00, f] => {
                let on = *f != 0;
                if on && !s.ptt {
                    self.ptt_on = now;
                }
                if !on
                    && s.ptt
                    && let Some(w) = &self.world
                {
                    // off: what went out between is decoded, off this thread
                    let (pk, a, proto) = (self.txq.clone(), self.ptt_on, w.proto);
                    let period = proto.timing().period_ms;
                    // the slot whose frame (0.5 s into it) is nearest: a clock that is ahead keys before the boundary
                    let slot_ms = (a as i64 + 500).div_euclid(period) * period;
                    self.pending.push((
                        slot_ms,
                        std::thread::spawn(move || decode_tx(&pk, a, now, slot_ms, proto)),
                    ));
                }
                s.ptt = on;
                vec![0xfb]
            }
            [0x1c, 0x00] => vec![0x1c, 0x00, s.ptt as u8],
            // the GPS clock: true UTC in whole seconds
            [0x23, 0x00] => {
                let t = (now as i64 - s.gps_lag_ms).div_euclid(1000);
                crate::cat::gps_body((!s.gps_no_fix).then_some(t))
            }
            _ => vec![0xfb],
        }
    }

    /// Our transmit audio, heard from `play_ms` (true UTC) on.
    fn tx_audio(&mut self, play_ms: f64, s: Vec<i16>) {
        let old = play_ms - 40_000.0;
        if self.txq.first().is_some_and(|(t, _)| *t < old - 5_000.0) {
            self.txq.retain(|(t, _)| *t > old);
        }
        self.txq.push((play_ms, s));
    }

    /// The world moves on with the clock, whether anybody listens or not: a slot that ended hears what we sent in it, and the next is made.
    fn tick(&mut self) {
        let now = self.now();
        let Some(w) = &mut self.world else { return };
        let period = w.proto.timing().period_ms;
        let slot = (now as i64).div_euclid(period) * period;
        let running = self.slots[0].as_ref().map(|s| s.0);
        if running == Some(slot) {
            return;
        }
        if let Some(prev) = running.filter(|p| *p >= self.first_full) {
            // the transmissions of the slot that ended; one that is still keyed is not over
            for (slot_ms, h) in std::mem::take(&mut self.pending) {
                let h = h.join().unwrap_or(TxHeard {
                    slot_ms,
                    text: None,
                    dt: None,
                    keyed_s: 0.0,
                });
                if let Some(text) = &h.text {
                    w.air.transmitted(h.slot_ms, text);
                }
                self.st.lock().unwrap().heard.push(h);
            }
            w.air.slot_over(prev);
        }
        let mut a = if slot >= self.first_full {
            self.st.lock().unwrap().rx_slots.push(slot);
            w.air.slot(slot)
        } else {
            vec![]
        };
        a.resize(w.proto.slot_samples(), 0);
        self.slots.swap(0, 1);
        self.slots[0] = Some((slot, a));
    }

    /// The 20 ms the receiver hears from `t` (true UTC, a multiple of 20 ms) on.
    fn rx_block(&self, t: f64) -> [i16; 160] {
        let mut o = [0i16; 160];
        for (slot, a) in self.slots.iter().flatten() {
            let off = ((t - *slot as f64) / 20.0).round();
            if off >= 0.0
                && let Some(b) = a.get(off as usize * 160..off as usize * 160 + 160)
            {
                o.copy_from_slice(b);
            }
        }
        o
    }
}

/// A client's session as the radio holds it.
struct Held {
    peer: SocketAddr,
    seen: Instant,
}

impl MockRadio {
    /// A radio with no world: it only answers the protocol; audio is sent by [`MockRadio::send_audio`].
    pub fn start(user: &str, pass: &str) -> MockRadio {
        Self::spawn(user, pass, None, Options::default())
    }

    /// A radio that streams `world`'s slots in real time and hears our transmissions into it.
    pub fn start_with_world(user: &str, pass: &str, world: World) -> MockRadio {
        Self::spawn(user, pass, Some(world), Options::default())
    }

    pub fn start_with(user: &str, pass: &str, world: World, o: Options) -> MockRadio {
        Self::spawn(user, pass, Some(world), o)
    }

    /// One audio packet with a chosen sequence, to the client's audio stream once it is ready (for the loss tests).
    pub fn send_audio(&self, seq: u16, samples: Vec<i16>) {
        let _ = self.inject.send((seq, samples));
    }

    /// Every packet is lost with this probability, in each direction.
    pub fn set_loss(&self, p: f64) {
        self.faults.loss.store((p * 1e6) as u32, Ordering::Relaxed);
    }

    /// The link: down, nothing passes in either direction; the radio goes on.
    pub fn set_link(&self, up: bool) {
        self.faults.down.store(!up, Ordering::Relaxed);
    }

    fn spawn(user: &str, pass: &str, world: Option<World>, o: Options) -> MockRadio {
        let sock = |a: &str| {
            let s = UdpSocket::bind(a).unwrap_or_else(|e| panic!("{a}: {e}"));
            s.set_nonblocking(true).unwrap();
            s
        };
        let ctl = sock(&o.bind);
        let ip = ctl.local_addr().unwrap().ip();
        let (aud, civ) = (sock(&format!("{ip}:0")), sock(&format!("{ip}:0")));
        let addr = ctl.local_addr().unwrap();
        let st = Arc::new(Mutex::new(MockState {
            freq: 7_074_000,
            ..Default::default()
        }));
        let (inject, inject_rx) = channel::<(u16, Vec<i16>)>();
        let (stop, faults) = (
            Arc::new(AtomicBool::new(false)),
            Arc::new(Faults::default()),
        );
        let (mut u, mut p) = ([0u8; 16], [0u8; 16]);
        passcode(user, &mut u);
        passcode(pass, &mut p);
        let rig = Rig::new(st.clone(), world, o.skew_ms);
        let (stop2, faults2) = (stop.clone(), faults.clone());
        let join = std::thread::Builder::new()
            .name("mock-ic705".into())
            .spawn(move || {
                serve(
                    rig,
                    [ctl, aud, civ],
                    (u, p),
                    &inject_rx,
                    &faults2,
                    &o,
                    &stop2,
                )
            })
            .unwrap();
        MockRadio {
            st,
            addr,
            inject,
            faults,
            stop,
            join: Some(join),
        }
    }
}

/// The network remote's three sockets, one thread.
fn serve(
    mut rig: Rig,
    [ctl, aud, civ]: [UdpSocket; 3],
    account: ([u8; 16], [u8; 16]),
    inject: &Receiver<(u16, Vec<i16>)>,
    faults: &Faults,
    o: &Options,
    stop: &AtomicBool,
) {
    let port = |s: &UdpSocket| s.local_addr().unwrap().port();
    let (aport, cport) = (port(&aud), port(&civ));
    let mut rng = Rng::new(o.seed);
    let mut lost = || {
        faults.down.load(Ordering::Relaxed)
            || rng.unit() * 1e6 < faults.loss.load(Ordering::Relaxed) as f64
    };
    let mut buf = vec![0u8; 2048];
    let mut held: Option<Held> = None;
    let mut refused: Option<SocketAddr> = None;
    let mut aud_peer: Option<SocketAddr> = None;
    let mut civ_seq: u16 = 0;
    // receive stream
    let mut rx_seq: u16 = 0;
    let mut next_pkt: Option<f64> = None;
    let mut t_ping = Instant::now();
    // transmit
    let mut tx_first: Option<f64> = None;
    let mut tx_last: Option<(u16, i64)> = None;
    while !stop.load(Ordering::Relaxed) {
        let mut idle = true;
        rig.tick();
        let tnow = rig.now();
        // a client that vanished: its session is held for a while, and its audio goes on into nowhere
        if held
            .as_ref()
            .is_some_and(|h| h.seen.elapsed() > Duration::from_millis(o.hold_ms.max(5_000)))
        {
            held = None;
            aud_peer = None;
        }
        if let Ok((n, from)) = ctl.recv_from(&mut buf)
            && !lost()
        {
            idle = false;
            let q = &buf[..n];
            let (len, typ) = (le32(q, 0), le16(q, 4));
            let mine = held.as_ref().is_some_and(|h| h.peer == from);
            if mine && let Some(h) = &mut held {
                h.seen = Instant::now();
            }
            let mut send = |r: &[u8]| {
                if !lost() {
                    let _ = ctl.send_to(r, from);
                }
            };
            if len == 0x10 && typ == 0x03 {
                send(&pkt(0x10, 0x04, 0));
            } else if len == 0x10 && typ == 0x06 {
                send(&pkt(0x10, 0x06, 1));
            } else if len == 0x10 && typ == 0x05 && mine {
                // the client leaves
                held = None;
                aud_peer = None;
            } else if n == 0x80 {
                rig.st.lock().unwrap().logins += 1;
                let mut r = pkt(0x60, 0, 0);
                // the token request goes back; refused when the account does not match
                r[0x1a..0x1c].copy_from_slice(&q[0x1a..0x1c]);
                if q[0x40..0x50] != account.0 || q[0x50..0x60] != account.1 {
                    r[0x30..0x34].copy_from_slice(&0xFEFF_FFFFu32.to_le_bytes());
                } else {
                    r[0x1c..0x20].copy_from_slice(&0xBEEFu32.to_le_bytes());
                    // the radio serves one client: a login beside a session it still holds gets no stream
                    let taken = o.hold_ms > 0 && held.as_ref().is_some_and(|h| h.peer != from);
                    refused = taken.then_some(from);
                    if !taken {
                        held = Some(Held {
                            peer: from,
                            seen: Instant::now(),
                        });
                        (aud_peer, next_pkt, tx_first, tx_last) = (None, None, None, None);
                    }
                }
                send(&r);
            } else if n == 0x40 && q[0x15] == 0x02 {
                // the token acknowledged: the capabilities, one radio
                let mut r = pkt(0x42 + 0x66, 0, 0);
                r[0x42 + 0x10..0x42 + 0x10 + 6].copy_from_slice(b"IC-705");
                r[0x42 + 0x52] = 0xA4;
                send(&r);
            } else if n == 0x90 && refused != Some(from) {
                rig.st.lock().unwrap().asked = Some((
                    q[0x10 + 0x62],
                    u32::from_be_bytes(q[0x7c..0x80].try_into().unwrap()),
                    u32::from_be_bytes(q[0x80..0x84].try_into().unwrap()),
                ));
                let mut r = pkt(0x50, 0, 0);
                r[0x42..0x44].copy_from_slice(&cport.to_be_bytes());
                r[0x46..0x48].copy_from_slice(&aport.to_be_bytes());
                send(&r);
            }
        }
        if let Ok((n, from)) = aud.recv_from(&mut buf)
            && !lost()
        {
            idle = false;
            let q = &buf[..n];
            let (len, typ) = (le32(q, 0), le16(q, 4));
            let mut send = |r: &[u8]| {
                if !lost() {
                    let _ = aud.send_to(r, from);
                }
            };
            if len == 0x10 && typ == 0x03 {
                send(&pkt(0x10, 0x04, 0));
            } else if len == 0x10 && typ == 0x06 {
                send(&pkt(0x10, 0x06, 1));
                (aud_peer, t_ping) = (Some(from), Instant::now());
            } else if len == 0x15 && typ == 0x07 && q[0x10] == 0 {
                // the client's own ping: answered, and the audio goes on
                t_ping = Instant::now();
                let mut r = q.to_vec();
                r[0x10] = 1;
                send(&r);
            } else if n == 0x18 + 320 && le16(q, 0x10) == 0x0080 {
                let s: Vec<i16> = q[0x18..]
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|b| i16::from_le_bytes(*b))
                    .collect();
                if rig.world.is_none() {
                    let seq = be16(q, 0x12);
                    rig.st.lock().unwrap().tx.push((seq, s.clone()));
                }
                // played TX_BUFFER_MS after the first packet, a packet every 20 ms: by the packet's own number, so a lost one is a gap; an empty buffer starts again
                let seq = be16(q, 0x12);
                let (seq0, no0) = *tx_last.get_or_insert((seq, 0));
                let no = no0 + seq.wrapping_sub(seq0) as i16 as i64;
                tx_last = Some((seq, no));
                let first = *tx_first.get_or_insert(tnow);
                let mut at = first + TX_BUFFER_MS + no as f64 * 20.0;
                if at < tnow {
                    // it came after its place had passed: the radio's buffer ran dry, and fills again
                    tx_first = Some(tnow - no as f64 * 20.0);
                    at = tnow + TX_BUFFER_MS;
                }
                rig.tx_audio(at, s);
            }
        }
        if let Ok((n, from)) = civ.recv_from(&mut buf)
            && !lost()
        {
            idle = false;
            let q = buf[..n].to_vec();
            let (len, typ) = (le32(&q, 0), le16(&q, 4));
            let mut send = |r: &[u8]| {
                if !lost() {
                    let _ = civ.send_to(r, from);
                }
            };
            if len == 0x10 && typ == 0x03 {
                send(&pkt(0x10, 0x04, 0));
            } else if len == 0x10 && typ == 0x06 {
                send(&pkt(0x10, 0x06, 1));
            } else if n > 0x15 && q[0x10] == 0xc1 && q[0x15] == 0xfe {
                // FE FE <radio> E0 cmd... FD
                let reply = rig.civ(&q[0x19..n - 1]);
                let mut f = vec![0xfe, 0xfe, 0xe0, 0xa4];
                f.extend_from_slice(&reply);
                f.push(0xfd);
                let mut r = pkt(0x15 + f.len(), 0, civ_seq);
                civ_seq = civ_seq.wrapping_add(1);
                r[0x10] = 0xc1;
                r[0x11..0x13].copy_from_slice(&(f.len() as u16).to_le_bytes());
                r[0x15..].copy_from_slice(&f);
                send(&r);
            }
        }
        if let Some(peer) = aud_peer {
            let mut send = |seq: u16, s: &[i16]| {
                let mut r = pkt(0x18 + 2 * s.len(), 0, seq);
                for (i, x) in s.iter().enumerate() {
                    r[0x18 + 2 * i..0x1a + 2 * i].copy_from_slice(&x.to_le_bytes());
                }
                if !lost() {
                    let _ = aud.send_to(&r, peer);
                }
            };
            while let Ok((seq, s)) = inject.try_recv() {
                send(seq, &s);
            }
            // the radio's receive stream against the UTC clock: a packet every 20 ms
            if rig.world.is_some() && t_ping.elapsed() < NO_PING {
                let t = *next_pkt.get_or_insert_with(|| {
                    // the burst of what the radio had buffered (silence here), then real time
                    for _ in 0..BURST_PACKETS {
                        send(rx_seq, &[0i16; 160]);
                        rx_seq = rx_seq.wrapping_add(1);
                    }
                    (tnow / 20.0).ceil() * 20.0
                });
                let mut t = t;
                let mut sent = 0;
                while t + 20.0 <= tnow && sent < 100 {
                    idle = false;
                    send(rx_seq, &rig.rx_block(t));
                    rx_seq = rx_seq.wrapping_add(1);
                    t += 20.0;
                    sent += 1;
                }
                next_pkt = Some(t);
            }
        }
        if idle {
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

/// The radio on a USB cable: a serial port that speaks CI-V, and its sound card.
///
/// The serial port is a pseudo-terminal under a name of its own (as `/dev/serial/by-id` has one), so the client's `stty`, its read timeout and what a pulled cable does to an open
/// port are the kernel's. The sound card is two TCP sockets, and [`stand_in_arecord`] / [`stand_in_aplay`] are the programs that read and write them, with ALSA's periods and buffer.
#[cfg(target_os = "linux")]
pub struct MockUsb {
    pub st: Arc<Mutex<MockState>>,
    /// The serial port's name; it does not exist while the cable is out.
    pub serial: std::path::PathBuf,
    /// Where the stand-ins for `arecord` and `aplay` connect.
    pub capture_port: u16,
    pub playback_port: u16,
    out: Arc<AtomicBool>,
    stop: Arc<AtomicBool>,
    join: Option<JoinHandle<()>>,
}

#[cfg(target_os = "linux")]
mod pty {
    use std::os::fd::AsRawFd;
    use std::os::unix::fs::OpenOptionsExt;
    // the C library std links (`posix_openpt(3)` is `open("/dev/ptmx")` on Linux)
    unsafe extern "C" {
        fn unlockpt(fd: i32) -> i32;
        fn ptsname_r(fd: i32, buf: *mut std::ffi::c_char, len: usize) -> i32;
    }

    /// A pseudo-terminal: its master (non-blocking) and the path of its slave.
    pub fn open() -> std::io::Result<(std::fs::File, std::path::PathBuf)> {
        const O_NOCTTY: i32 = 0o400;
        const O_NONBLOCK: i32 = 0o4000;
        let m = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(O_NOCTTY | O_NONBLOCK)
            .open("/dev/ptmx")?;
        let mut buf = [0u8; 64];
        // SAFETY: `m` is open, and `buf` is as long as is said
        let ok = unsafe {
            unlockpt(m.as_raw_fd()) == 0
                && ptsname_r(m.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) == 0
        };
        if !ok {
            return Err(std::io::Error::last_os_error());
        }
        let n = buf.iter().position(|&b| b == 0).unwrap_or(0);
        Ok((m, String::from_utf8_lossy(&buf[..n]).into_owned().into()))
    }
}

/// What the card says to a program that opens it; one that is not there hangs up.
const HERE: [u8; 1] = *b"!";

fn open_card(port: u16) -> std::io::Result<std::net::TcpStream> {
    use std::io::Read;
    let mut s = std::net::TcpStream::connect(("127.0.0.1", port))?;
    s.read_exact(&mut [0u8; 1])
        .map_err(|_| std::io::Error::other("audio open error: No such file or directory"))?;
    Ok(s)
}

/// A block of what `aplay` played: when its first sample came out of the card (this machine's clock, ms) and 20 ms of 48 kHz stereo.
const PLAYED: usize = 8 + 3_840;

#[cfg(target_os = "linux")]
impl MockUsb {
    /// `dir`: where the serial port's name is put. `echo`: the radio's "USB Echo Back" menu.
    pub fn start(world: World, dir: &std::path::Path, echo: bool, skew_ms: i64) -> Self {
        let st = Arc::new(Mutex::new(MockState {
            freq: 7_074_000,
            ..Default::default()
        }));
        let rig = Rig::new(st.clone(), Some(world), skew_ms);
        let listen = || {
            let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
            l.set_nonblocking(true).unwrap();
            l
        };
        let (cap, play) = (listen(), listen());
        let port = |l: &std::net::TcpListener| l.local_addr().unwrap().port();
        let (capture_port, playback_port) = (port(&cap), port(&play));
        let serial = dir.join("usb-Icom_Inc._IC-705_MOCK-if00");
        let (out, stop) = (
            Arc::new(AtomicBool::new(false)),
            Arc::new(AtomicBool::new(false)),
        );
        let (serial2, out2, stop2) = (serial.clone(), out.clone(), stop.clone());
        // the port is there when this returns
        let first = pty::open().expect("a pseudo-terminal");
        let _ = std::fs::remove_file(&serial);
        std::os::unix::fs::symlink(&first.1, &serial).unwrap();
        let join = std::thread::Builder::new()
            .name("mock-usb".into())
            .spawn(move || serve_usb(rig, first.0, [cap, play], &serial2, echo, &out2, &stop2))
            .unwrap();
        Self {
            st,
            serial,
            capture_port,
            playback_port,
            out,
            stop,
            join: Some(join),
        }
    }

    /// The cable: out, the port and the card are gone, and the radio stays as it was (keyed, if it was).
    pub fn pull(&self) {
        self.out.store(true, Ordering::Relaxed);
    }
    pub fn plug(&self) {
        self.out.store(false, Ordering::Relaxed);
    }

    /// A directory with an `arecord` and an `aplay` for the client's `PATH`: shell lines that run `mock_ic705` (at `bin`) as the stand-ins.
    pub fn programs(&self, dir: &std::path::Path, bin: &str) -> std::io::Result<()> {
        use std::os::unix::fs::PermissionsExt;
        std::fs::create_dir_all(dir)?;
        for (name, port) in [
            ("arecord", self.capture_port),
            ("aplay", self.playback_port),
        ] {
            let p = dir.join(name);
            std::fs::write(
                &p,
                format!("#!/bin/sh\nexec '{bin}' --{name} {port} \"$@\"\n"),
            )?;
            std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o755))?;
        }
        Ok(())
    }
}

#[cfg(target_os = "linux")]
impl Drop for MockUsb {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
        let _ = std::fs::remove_file(&self.serial);
    }
}

#[cfg(target_os = "linux")]
fn serve_usb(
    mut rig: Rig,
    port: std::fs::File,
    [cap, play]: [std::net::TcpListener; 2],
    name: &std::path::Path,
    echo: bool,
    out: &AtomicBool,
    stop: &AtomicBool,
) {
    use crate::audio::{Down6, Up6};
    use std::io::{Read, Write};
    let mut port = Some(port);
    let mut reader: Vec<u8> = vec![];
    let mut to_card: Option<(std::net::TcpStream, f64, Up6)> = None;
    let mut from_card: Option<(std::net::TcpStream, Vec<u8>, Down6)> = None;
    let mut buf = vec![0u8; 16_384];
    let mut last_play = 0.0f64;
    while !stop.load(Ordering::Relaxed) {
        let mut idle = true;
        rig.tick();
        let now = rig.now();
        if out.load(Ordering::Relaxed) {
            // the cable is out: what was open is dead, and nothing answers
            if port.take().is_some() {
                let _ = std::fs::remove_file(name);
            }
            (to_card, from_card) = (None, None);
            while cap.accept().is_ok() || play.accept().is_ok() {}
            std::thread::sleep(Duration::from_millis(5));
            continue;
        }
        if port.is_none() {
            let (m, path) = pty::open().expect("a pseudo-terminal");
            reader.clear();
            let _ = std::fs::remove_file(name);
            std::os::unix::fs::symlink(path, name).expect("the port's name");
            port = Some(m);
        }
        // CI-V (a port nobody has open reads as an error: nothing to do)
        let p = port.as_mut().unwrap();
        if let Ok(n @ 1..) = p.read(&mut buf) {
            idle = false;
            reader.extend_from_slice(&buf[..n]);
            while let Some(e) = reader.iter().position(|&b| b == 0xfd) {
                let f: Vec<u8> = reader.drain(..=e).collect();
                let Some(a) = f.windows(2).position(|w| w == [0xfe, 0xfe]) else {
                    continue;
                };
                let f = &f[a..];
                if f.len() < 6 || f[2] != 0xa4 {
                    continue;
                }
                let mut r = if echo { f.to_vec() } else { vec![] };
                r.extend_from_slice(&[0xfe, 0xfe, 0xe0, 0xa4]);
                r.extend_from_slice(&rig.civ(&f[4..f.len() - 1]));
                r.push(0xfd);
                let _ = p.write_all(&r);
            }
        }
        // the card's receive side: 20 ms at a time, from now on for a program that just started
        if let Ok((mut s, _)) = cap.accept() {
            let _ = s.set_nonblocking(false);
            let _ = s.write_all(&HERE);
            to_card = Some((s, (now / 20.0).floor() * 20.0, Up6::new()));
        }
        if let Some((s, t, up)) = &mut to_card {
            let mut ok = true;
            while ok && *t + 20.0 <= now {
                idle = false;
                let mut o = vec![];
                up.process(&rig.rx_block(*t), &mut o);
                let b: Vec<u8> = o
                    .iter()
                    .flat_map(|x| x.to_le_bytes().into_iter().chain(x.to_le_bytes()))
                    .collect();
                ok = s.write_all(&b).is_ok();
                *t += 20.0;
            }
            if !ok {
                to_card = None;
            }
        }
        // and what it played of ours
        if let Ok((mut s, _)) = play.accept() {
            let _ = s.set_nonblocking(true);
            let _ = s.write_all(&HERE);
            from_card = Some((s, vec![], Down6::new()));
        }
        if let Some((s, b, down)) = &mut from_card {
            match s.read(&mut buf) {
                Ok(0) => from_card = None,
                Ok(n) => {
                    idle = false;
                    b.extend_from_slice(&buf[..n]);
                    while b.len() >= PLAYED {
                        let r: Vec<u8> = b.drain(..PLAYED).collect();
                        let at = f64::from_le_bytes(r[..8].try_into().unwrap());
                        let mono: Vec<i16> = r[8..]
                            .as_chunks::<4>()
                            .0
                            .iter()
                            .map(|f| i16::from_le_bytes([f[0], f[1]]))
                            .collect();
                        let mut o = vec![];
                        down.process(&mono, &mut o);
                        let gap = at - last_play;
                        if gap.abs() > 1.0 && last_play > 0.0 {
                            let mut st = rig.st.lock().unwrap();
                            if st.ptt {
                                st.tx_gaps.push((at + rig.skew_ms as f64, gap));
                            }
                        }
                        last_play = at + 20.0;
                        rig.tx_audio(at + rig.skew_ms as f64, o);
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
                Err(_) => from_card = None,
            }
        }
        if idle {
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

/// `--period-time=20000` (us) in a program's arguments, as ms.
fn alsa_ms(args: &[String], name: &str, default: f64) -> f64 {
    args.iter()
        .find_map(|a| a.strip_prefix(name)?.strip_prefix('=')?.parse::<f64>().ok())
        .map_or(default, |us| us / 1000.0)
}

/// `arecord`'s part: the card's audio to stdout a period at a time (its default: a quarter of its 500 ms buffer). Ends when the card is gone.
pub fn stand_in_arecord(port: u16, args: &[String]) -> std::io::Result<()> {
    use std::io::{Read, Write};
    let mut s = open_card(port)?;
    let period = alsa_ms(args, "--period-time", 125.0);
    let mut b = vec![0u8; (period * 192.0) as usize / 4 * 4];
    let mut out = std::io::stdout().lock();
    loop {
        s.read_exact(&mut b)?;
        out.write_all(&b)?;
        out.flush()?;
    }
}

/// `aplay`'s part: stdin into a buffer of its size, a period at a time, played in real time once it is full; each 20 ms goes to the mock with the time it was heard at. Ends when the
/// card is gone.
pub fn stand_in_aplay(port: u16, args: &[String]) -> std::io::Result<()> {
    use std::io::{Read, Write};
    let mut s = open_card(port)?;
    let buffer = alsa_ms(args, "--buffer-time", 500.0);
    let period = alsa_ms(args, "--period-time", buffer / 4.0);
    // whole blocks of 20 ms
    let blocks = (period / 20.0).round().max(1.0) as usize;
    let mut b = vec![0u8; blocks * (PLAYED - 8)];
    // where the buffered audio ends; none: it is filling
    let mut end: Option<f64> = None;
    let mut filling: Vec<Vec<u8>> = vec![];
    let mut stdin = std::io::stdin().lock();
    let send = |s: &mut std::net::TcpStream, at: f64, b: &[u8]| -> std::io::Result<()> {
        for (i, c) in b.chunks(PLAYED - 8).enumerate() {
            s.write_all(&(at + i as f64 * 20.0).to_le_bytes())?;
            s.write_all(c)?;
        }
        Ok(())
    };
    loop {
        // (a card that is gone is noticed here too, not only at the next write)
        stdin.read_exact(&mut b)?;
        let now = machine_ms();
        let len = blocks as f64 * 20.0;
        match end {
            // an underrun: the buffer fills again before anything is heard
            Some(e) if e < now => end = None,
            _ => {}
        }
        match &mut end {
            None => {
                filling.push(b.clone());
                if filling.len() as f64 * len >= buffer - len / 2.0 {
                    let mut at = now;
                    for f in filling.drain(..) {
                        send(&mut s, at, &f)?;
                        at += len;
                    }
                    end = Some(at);
                }
            }
            Some(e) => {
                send(&mut s, *e, &b)?;
                *e += len;
                // the buffer takes the next period when one has been played
                let wait = *e + len - buffer - now;
                if wait > 0.0 {
                    std::thread::sleep(Duration::from_micros((wait * 1000.0) as u64));
                }
            }
        }
    }
}

impl Drop for MockRadio {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mfsk_core::encoder::{self, TxAudio};

    /// A frame placed exactly where the protocol puts it (0.5 s into the slot) and decoded by the mock's own path: the DT it reports is the decoder's convention, the zero that
    /// the DT of a real transmission is judged against.
    #[test]
    fn an_exactly_placed_frame_decodes_at_the_mocks_zero_dt() {
        for (proto, start_ms) in [(Proto::Ft8, 500.0), (Proto::Ft4, 500.0)] {
            let enc = encoder::encode(proto.mode(), "CQ JL1NIE PM95").unwrap();
            let audio = enc.synthesize_i16(&TxAudio::new(8000, 1000.0), 4000);
            let slot_ms = 1_796_783_100_000i64 / 15_000 * 15_000;
            let on = slot_ms as f64 + start_ms - 100.0;
            // one packet carrying the whole frame, "played" from the slot start + 0.5 s
            let pk = vec![(slot_ms as f64 + start_ms, audio.clone())];
            let h = decode_tx(&pk, on, on + 20_000.0, slot_ms, proto);
            println!("{proto:?}: {:?}", h);
            assert_eq!(h.text.as_deref(), Some("CQ JL1NIE PM95"));
            // the decoder's own DT for a frame placed exactly (measured 2026-12-09: FT8 -0.025 s, FT4 +0.048 s): not zero, and the zero of the mock's timing check
            let dt = h.dt.unwrap();
            assert!(dt.abs() < 0.06, "{proto:?}: {dt}");
        }
    }

    /// A client whose clock is 0.25 s ahead keys before the slot's boundary: its frame is heard in the slot it was meant for, 0.25 s early.
    #[test]
    fn a_frame_keyed_before_the_boundary_is_heard_in_its_slot() {
        let st = Arc::new(Mutex::new(MockState::default()));
        let world = World {
            air: Box::new(crate::air::Crowd::new(1)),
            proto: Proto::Ft4,
        };
        let mut rig = Rig::new(st, Some(world), 0);
        let slot = (machine_ms() as i64).div_euclid(7_500) * 7_500;
        // true UTC is 50 ms before the boundary at the key
        rig.skew_ms = slot - 50 - machine_ms() as i64;
        rig.civ(&[0x1c, 0x00, 0x01]);
        let enc = encoder::encode(Proto::Ft4.mode(), "CQ JL1NIE PM95").unwrap();
        rig.tx_audio(
            slot as f64 + 250.0,
            enc.synthesize_i16(&TxAudio::new(8000, 1000.0), 4000),
        );
        rig.skew_ms += 6_000;
        rig.civ(&[0x1c, 0x00, 0x00]);
        let h = rig.pending.pop().unwrap().1.join().unwrap();
        assert_eq!(h.slot_ms, slot);
        assert_eq!(h.text.as_deref(), Some("CQ JL1NIE PM95"), "{h:?}");
        assert!((h.dt.unwrap() - 0.048 + 0.25).abs() < 0.03, "{h:?}");
    }
}
