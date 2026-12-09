// SPDX-License-Identifier: GPL-3.0-only
//! A mock IC-705 network remote: the radio's side of the protocol `icomnet` (and the Pico's `icom.rs`) speaks, on 127.0.0.1, so a whole activation can be run over the
//! network path with no radio: login, capabilities, the stream request, the status, the CI-V stream, the audio stream both ways.
//!
//! What stands behind it is a **world** (an [`Air`]): a recording ([`crate::air::WavAir`]) or a simulated far station ([`crate::air::SimAir`]). The mock plays the radio's part in
//! real time against the UTC clock:
//! - **Receive**: the world's slot audio is streamed as 160-sample packets, one every 20 ms, each at its UTC place: packet `k` of a slot carries the samples `160 k ..` of it, so a
//!   client that anchors the slot on its boundary reads the signal where the recording has it. The radio's first buffered 1.4 s come as a burst, as the IC-705's did. The slot
//!   in progress when the stream starts is silence (the world is asked for whole slots only).
//! - **Transmit**: our audio packets are placed where the radio would play them (the first packet's arrival + the stream request's TX buffer, 150 ms, then 20 ms a packet),
//!   gated by the PTT the CI-V stream set, and **decoded by the library** at PTT off. The text, if any, is what the far station hears (`Air::transmitted`), so a frame sent
//!   too early, too late, with the wrong tones or without the PTT is a frame nobody answers. The decode's DT is kept: the check of our transmit timing.
//!
//! Written from `icom.rs`'s reading of the protocol, as `icomnet` was: the same reading on both sides. It shows the client's plumbing and timing, not that an IC-705 agrees.

use crate::air::{Air, Proto};
use crate::icomnet::{be16, hdr, le16, le32, passcode};
use mfsk_app_shared_hosttest::civ_frame;
use mfsk_serve::Stream;
use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

const RADIO_ID: u32 = 0x1111;
/// The radio's TX buffer, as the stream request asks for it (`icomnet::BUFFER_MS`).
const TX_BUFFER_MS: f64 = 150.0;
/// The radio's burst of buffered audio at the start of a stream (IC-705, 2026-12-06: the first 1.4 s).
const BURST_PACKETS: u32 = 70;

/// A transmission as the mock heard it on the air.
#[derive(Clone, Debug)]
pub struct TxHeard {
    pub slot_ms: i64,
    /// The decoded message, if the library decoded one from what the radio would have sent out.
    pub text: Option<String>,
    /// Its DT, seconds against the slot's nominal start of the frame (0.5 s into an FT8 slot).
    pub dt: Option<f32>,
}

/// What the mock saw and holds.
#[derive(Default)]
pub struct MockState {
    pub freq: u32,
    pub ptt: bool,
    /// The TX audio packets as they arrived: (sequence BE, samples).
    pub tx: Vec<(u16, Vec<i16>)>,
    /// The stream request's codec byte and the client's CI-V and audio ports.
    pub asked: Option<(u8, u32, u32)>,
    pub logins: u32,
    pub civ_cmds: Vec<Vec<u8>>,
    /// Every transmission decoded at its PTT off.
    pub heard: Vec<TxHeard>,
    /// Slots the mock streamed to the client whole.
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

pub struct MockRadio {
    pub st: Arc<Mutex<MockState>>,
    pub addr: SocketAddr,
    inject: Sender<(u16, Vec<i16>)>,
    stop: Arc<AtomicBool>,
}

fn pkt(len: usize, typ: u16, seq: u16) -> Vec<u8> {
    let mut b = vec![0u8; len];
    hdr(&mut b, len as u32, typ, seq, RADIO_ID, 0x2222);
    b
}

fn now_ms() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0.0, |d| d.as_secs_f64() * 1000.0)
}

/// A transmission waiting to be decoded.
struct TxJob {
    slot_ms: i64,
    handle: JoinHandle<TxHeard>,
}

/// What the radio put on the air between `on` and `off` (UTC ms), from the packets as they arrived, placed in the slot at `slot_ms`; decoded as a slot is.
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

impl MockRadio {
    /// A radio with no world: it only answers the protocol; audio is sent by [`MockRadio::send_audio`].
    pub fn start(user: &str, pass: &str) -> MockRadio {
        Self::spawn(user, pass, None, "127.0.0.1:0")
    }

    /// A radio that streams `world`'s slots in real time and hears our transmissions into it.
    pub fn start_with_world(user: &str, pass: &str, world: World) -> MockRadio {
        Self::start_with_world_on(user, pass, world, "127.0.0.1:0")
    }

    /// [`MockRadio::start_with_world`] with the control socket on `bind` (a radio's is `:50001`); the audio and CI-V sockets are on the same address, any port.
    pub fn start_with_world_on(user: &str, pass: &str, mut world: World, bind: &str) -> MockRadio {
        // the world runs the protocol the mock streams slots of
        let _ = world.air.set_proto(world.proto);
        Self::spawn(user, pass, Some(world), bind)
    }

    /// One audio packet with a chosen sequence, to the client's audio stream once it is ready (for the loss tests).
    pub fn send_audio(&self, seq: u16, samples: Vec<i16>) {
        let _ = self.inject.send((seq, samples));
    }

    fn spawn(user: &str, pass: &str, world: Option<World>, bind: &str) -> MockRadio {
        let sock = |a: &str| {
            let s = UdpSocket::bind(a).unwrap_or_else(|e| panic!("{a}: {e}"));
            s.set_nonblocking(true).unwrap();
            s
        };
        let ctl = sock(bind);
        let ip = ctl.local_addr().unwrap().ip();
        let (aud, civ) = (sock(&format!("{ip}:0")), sock(&format!("{ip}:0")));
        let addr = ctl.local_addr().unwrap();
        let (aport, cport) = (
            aud.local_addr().unwrap().port(),
            civ.local_addr().unwrap().port(),
        );
        let st = Arc::new(Mutex::new(MockState {
            freq: 7_074_000,
            ..Default::default()
        }));
        let (inject, inject_rx) = channel::<(u16, Vec<i16>)>();
        let stop = Arc::new(AtomicBool::new(false));
        let (st2, stop2) = (st.clone(), stop.clone());
        let (mut u, mut p) = ([0u8; 16], [0u8; 16]);
        passcode(user, &mut u);
        passcode(pass, &mut p);
        std::thread::Builder::new()
            .name("mock-ic705".into())
            .spawn(move || {
                let mut world = world;
                let mut buf = vec![0u8; 2048];
                let mut aud_peer: Option<SocketAddr> = None;
                let mut aud_ready = false;
                let mut civ_seq: u16 = 0;
                // receive stream
                let mut rx_seq: u16 = 0;
                let mut next_pkt: Option<f64> = None;
                let mut first_full: f64 = 0.0;
                let mut cur: Option<(i64, Vec<i16>)> = None;
                // transmit
                let mut txq: Vec<(f64, Vec<i16>)> = vec![];
                let mut tx_first: Option<f64> = None;
                let mut tx_n: u64 = 0;
                let mut ptt_on: f64 = 0.0;
                let mut pending: Option<TxJob> = None;
                while !stop2.load(Ordering::Relaxed) {
                    let mut idle = true;
                    let tnow = now_ms();
                    if let Ok((n, from)) = ctl.recv_from(&mut buf) {
                        idle = false;
                        let q = &buf[..n];
                        let (len, typ) = (le32(q, 0), le16(q, 4));
                        if len == 0x10 && typ == 0x03 {
                            let _ = ctl.send_to(&pkt(0x10, 0x04, 0), from);
                        } else if len == 0x10 && typ == 0x06 {
                            let _ = ctl.send_to(&pkt(0x10, 0x06, 1), from);
                        } else if n == 0x80 {
                            st2.lock().unwrap().logins += 1;
                            let mut r = pkt(0x60, 0, 0);
                            // the token request goes back; refused when the account does not match
                            r[0x1a..0x1c].copy_from_slice(&q[0x1a..0x1c]);
                            if q[0x40..0x50] != u || q[0x50..0x60] != p {
                                r[0x30..0x34].copy_from_slice(&0xFEFF_FFFFu32.to_le_bytes());
                            } else {
                                r[0x1c..0x20].copy_from_slice(&0xBEEFu32.to_le_bytes());
                            }
                            let _ = ctl.send_to(&r, from);
                        } else if n == 0x40 && q[0x15] == 0x02 {
                            // the token acknowledged: the capabilities, one radio
                            let mut r = pkt(0x42 + 0x66, 0, 0);
                            r[0x42 + 0x10..0x42 + 0x10 + 6].copy_from_slice(b"IC-705");
                            r[0x42 + 0x52] = 0xA4;
                            let _ = ctl.send_to(&r, from);
                        } else if n == 0x90 {
                            st2.lock().unwrap().asked = Some((
                                q[0x10 + 0x62],
                                u32::from_be_bytes(q[0x7c..0x80].try_into().unwrap()),
                                u32::from_be_bytes(q[0x80..0x84].try_into().unwrap()),
                            ));
                            let mut r = pkt(0x50, 0, 0);
                            r[0x42..0x44].copy_from_slice(&cport.to_be_bytes());
                            r[0x46..0x48].copy_from_slice(&aport.to_be_bytes());
                            let _ = ctl.send_to(&r, from);
                        }
                    }
                    if let Ok((n, from)) = aud.recv_from(&mut buf) {
                        idle = false;
                        let q = &buf[..n];
                        let (len, typ) = (le32(q, 0), le16(q, 4));
                        aud_peer = Some(from);
                        if len == 0x10 && typ == 0x03 {
                            let _ = aud.send_to(&pkt(0x10, 0x04, 0), from);
                        } else if len == 0x10 && typ == 0x06 {
                            let _ = aud.send_to(&pkt(0x10, 0x06, 1), from);
                            aud_ready = true;
                        } else if n == 0x18 + 320 && le16(q, 0x10) == 0x0080 {
                            let s: Vec<i16> = q[0x18..]
                                .as_chunks::<2>()
                                .0
                                .iter()
                                .map(|b| i16::from_le_bytes(*b))
                                .collect();
                            // played TX_BUFFER_MS after the first packet, a packet every 20 ms
                            let first = *tx_first.get_or_insert(tnow);
                            txq.push((first + TX_BUFFER_MS + tx_n as f64 * 20.0, s.clone()));
                            tx_n += 1;
                            txq.retain(|(t, _)| *t > tnow - 40_000.0);
                            st2.lock().unwrap().tx.push((be16(q, 0x12), s));
                        }
                    }
                    if let Ok((n, from)) = civ.recv_from(&mut buf) {
                        idle = false;
                        let q = buf[..n].to_vec();
                        let (len, typ) = (le32(&q, 0), le16(&q, 4));
                        if len == 0x10 && typ == 0x03 {
                            let _ = civ.send_to(&pkt(0x10, 0x04, 0), from);
                        } else if len == 0x10 && typ == 0x06 {
                            let _ = civ.send_to(&pkt(0x10, 0x06, 1), from);
                        } else if n > 0x15 && q[0x10] == 0xc1 && q[0x15] == 0xfe {
                            // FE FE <radio> E0 cmd... FD
                            let cmd = &q[0x19..n - 1];
                            let mut s = st2.lock().unwrap();
                            s.civ_cmds.push(cmd.to_vec());
                            let reply: Vec<u8> = match cmd {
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
                                        ptt_on = tnow;
                                    }
                                    if !on && s.ptt {
                                        // off: what went out between is decoded, off this thread
                                        if let Some(w) = &world {
                                            let (pk, a, b, proto) =
                                                (txq.clone(), ptt_on, tnow, w.proto);
                                            let period = proto.timing().period_ms;
                                            let slot_ms = (a as i64).div_euclid(period) * period;
                                            pending = Some(TxJob {
                                                slot_ms,
                                                handle: std::thread::spawn(move || {
                                                    decode_tx(&pk, a, b, slot_ms, proto)
                                                }),
                                            });
                                        }
                                    }
                                    s.ptt = on;
                                    vec![0xfb]
                                }
                                [0x1c, 0x00] => vec![0x1c, 0x00, s.ptt as u8],
                                // the GPS clock: true UTC (the mock's clock is the machine's real one) in whole seconds
                                [0x23, 0x00] => {
                                    let t = (now_ms() as i64 - s.gps_lag_ms).div_euclid(1000);
                                    crate::cat::gps_body((!s.gps_no_fix).then_some(t))
                                }
                                _ => vec![0xfb],
                            };
                            drop(s);
                            let mut f = vec![0xfe, 0xfe, 0xe0, 0xa4];
                            f.extend_from_slice(&reply);
                            f.push(0xfd);
                            let mut r = pkt(0x15 + f.len(), 0, civ_seq);
                            civ_seq += 1;
                            r[0x10] = 0xc1;
                            r[0x11..0x13].copy_from_slice(&(f.len() as u16).to_le_bytes());
                            r[0x15..].copy_from_slice(&f);
                            let _ = civ.send_to(&r, from);
                        }
                    }
                    if aud_ready {
                        while let Ok((seq, s)) = inject_rx.try_recv() {
                            let mut r = pkt(0x18 + 2 * s.len(), 0, seq);
                            for (i, x) in s.iter().enumerate() {
                                r[0x18 + 2 * i..0x1a + 2 * i].copy_from_slice(&x.to_le_bytes());
                            }
                            let _ = aud.send_to(&r, aud_peer.unwrap());
                        }
                    }
                    // the radio's receive stream against the UTC clock: a packet every 20 ms from the slot the world has
                    if let (true, Some(w)) = (aud_ready, world.as_mut()) {
                        let period = w.proto.timing().period_ms;
                        let peer = aud_peer.unwrap();
                        let send = |seq: &mut u16, s: &[i16]| {
                            let mut r = pkt(0x18 + 2 * s.len(), 0, *seq);
                            *seq = seq.wrapping_add(1);
                            for (i, x) in s.iter().enumerate() {
                                r[0x18 + 2 * i..0x1a + 2 * i].copy_from_slice(&x.to_le_bytes());
                            }
                            let _ = aud.send_to(&r, peer);
                        };
                        if next_pkt.is_none() {
                            // the burst of what the radio had buffered (silence here: there was no signal before the stream), then real time; whole slots from the next boundary
                            for _ in 0..BURST_PACKETS {
                                send(&mut rx_seq, &[0i16; 160]);
                            }
                            next_pkt = Some((tnow / 20.0).ceil() * 20.0);
                            first_full = ((tnow / period as f64).floor() + 1.0) * period as f64;
                        }
                        let mut sent = 0;
                        while let Some(t) = next_pkt
                            && t + 20.0 <= tnow
                            && sent < 100
                        {
                            idle = false;
                            let slot_ms = (t as i64).div_euclid(period) * period;
                            if cur.as_ref().is_none_or(|(s, _)| *s != slot_ms) {
                                // the slot that ended: what we sent in it is heard by the world, then the world moves on
                                if let Some((prev, _)) = cur.take()
                                    && prev as f64 >= first_full
                                {
                                    if let Some(j) = pending.take() {
                                        let h = j.handle.join().unwrap_or(TxHeard {
                                            slot_ms: j.slot_ms,
                                            text: None,
                                            dt: None,
                                        });
                                        if let Some(text) = &h.text {
                                            w.air.transmitted(h.slot_ms, text);
                                        }
                                        st2.lock().unwrap().heard.push(h);
                                    }
                                    w.air.slot_over(prev);
                                }
                                let n = w.proto.slot_samples();
                                let mut a = if slot_ms as f64 >= first_full {
                                    st2.lock().unwrap().rx_slots.push(slot_ms);
                                    w.air.slot(slot_ms)
                                } else {
                                    vec![]
                                };
                                a.resize(n, 0);
                                cur = Some((slot_ms, a));
                            }
                            let (_, a) = cur.as_ref().unwrap();
                            let off = (((t - slot_ms as f64) / 20.0).round() as usize) * 160;
                            send(&mut rx_seq, &a[off..off + 160]);
                            next_pkt = Some(t + 20.0);
                            sent += 1;
                        }
                    }
                    if idle {
                        std::thread::sleep(Duration::from_millis(1));
                    }
                }
            })
            .unwrap();
        MockRadio {
            st,
            addr,
            inject,
            stop,
        }
    }
}

impl Drop for MockRadio {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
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
}
