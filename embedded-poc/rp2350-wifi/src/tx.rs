// SPDX-License-Identifier: GPL-3.0-only
//! The transmit side of the IC-705 session: the TX audio as a stream and a frame in it, and when the radio is keyed.
//!
//! The way `icom_rx.py` measured right on 2026-12-06 (`docs/notes/IC705_NETWORK_REMOTE.md`, "Transmitting"): the TX audio goes **all the time**, 160 samples
//! (20 ms at 8 kHz) a packet, silence between transmissions, as wfview's audio input does (`icomudpaudio.cpp` 120-150), so the radio's buffer holds its latency
//! (150 ms, asked for in the stream request) when the frame comes; sent only while keyed the buffer ran near empty and the output carried copies 100 Hz either
//! side at -10 dB. The frame's samples replace the silence from the boundary + 0.5 s - 150 ms (the radio plays them 150 ms later: DT 0), made 160 at a time
//! by the library's `synthesize_i16_stream` (the pulse and the ramps, 16 KB at 8 kHz, taken at the frame's start and given back at its end; 36 KB until the library stopped keeping the
//! pulse times the peak and a symbol's row, which with the previous slot's tail took the heap to 374 KB of 380); amplitude 4 000
//! (ALC about 20, the set power: 8 000 drove the ALC to 56). PTT over CI-V (0x1C 00 01 / 00) 0.2 s before the boundary and 0.3 s after the last sample is sent.
//!
//! A packet that comes due while core 0 is busy (its share of an emit) is late: silence that is behind is skipped rather than sent in a burst, so the radio's
//! buffer is not filled past its latency. The frame itself is never skipped: in our slot nothing is decoded (`qso::keyed_slot`), so core 0 is not taken.

use mfsk_core::engine::tx::{TxI16Stream, synthesize_i16_stream};
use mfsk_core::ft8::Ft8;

use crate::info;
use crate::qso::{self, Frame};
use crate::tx_plan;

/// The radio's TX buffer, as asked for in the stream request (ms there).
pub const BUFFER_NS: i64 = 150_000_000;
pub const BUFFER_MS: u32 = 150;
const RATE: u32 = 8_000;
pub const BLOCK: usize = 160;
const NS_PER_SAMPLE: i64 = 125_000;
const AMPLITUDE: i16 = 4_000;
const PTT_LEAD_NS: i64 = 200_000_000;
const UNKEY_AFTER_NS: i64 = 300_000_000;
/// Silence this far behind is skipped.
const SKIP_BEHIND_NS: i64 = 100_000_000;

pub const PTT_ON: &[u8] = &[0x1c, 0x00, 0x01];
pub const PTT_OFF: &[u8] = &[0x1c, 0x00, 0x00];

pub struct Tx {
    /// The UTC (ns) the stream's sample 0 was sent at, and the samples sent since.
    t0: Option<i64>,
    n: u64,
    /// The audio packets' own sequence (big endian in the packet).
    pub aseq: u16,
    pending: Option<Frame>,
    stream: Option<TxI16Stream>,
    slot_s: i64,
    text: heapless::String<40>,
    pub keyed: bool,
    /// The UTC (ns) the frame's last sample was sent: unkeyed 0.3 s later.
    done_at: Option<i64>,
    /// The meters read once a frame (0: not yet, 1: ALC asked, 2: Po asked).
    metered: u8,
    /// Silence skipped (core 0 was busy), samples.
    pub skipped: u64,
    /// When PTT on was sent and the radio's answers (FB) counted then: the frame is dropped if none comes in [`PTT_ACK_NS`].
    ptt_at: Option<(i64, u32)>,
}

/// The radio's answer to PTT on is awaited this long.
const PTT_ACK_NS: i64 = 1_000_000_000;

impl Tx {
    pub fn new() -> Self {
        Self {
            t0: None,
            n: 0,
            aseq: 0,
            pending: None,
            stream: None,
            slot_s: 0,
            text: heapless::String::new(),
            keyed: false,
            done_at: None,
            metered: 0,
            skipped: 0,
            ptt_at: None,
        }
    }

    /// The CI-V command due now, if any: PTT on before the boundary, the meters once, PTT off after the frame (or at the key limit, or on an abort). `civ_up`:
    /// the radio's CI-V has answered in this session; `oks`: its answers (FB) so far. A frame is not keyed without the CI-V, and is dropped (PTT off sent
    /// anyway) when PTT on gets no answer in 1 s: the board must not believe it transmitted when the radio was never keyed (2026-12-06: it logged `PTT on`
    /// for two frames the radio never got).
    pub fn civ(&mut self, now: i64, civ_up: bool, oks: u32) -> Option<&'static [u8]> {
        if qso::ABORT.swap(false, core::sync::atomic::Ordering::AcqRel) {
            let had = self.pending.take().is_some() | self.stream.take().is_some();
            if self.keyed || had {
                self.done_at = Some(now - UNKEY_AFTER_NS);
                info!("tx: stopped by the operator");
            }
        }
        if self.pending.is_none() && self.stream.is_none() && !self.keyed
            && let Some(f) = qso::take_frame()
        {
            self.slot_s = f.slot_s;
            self.text = f.text.clone();
            self.pending = Some(f);
            self.metered = 0;
            self.done_at = None;
        }
        let b = self.slot_s * 1_000_000_000;
        if !self.keyed && self.done_at.is_none() && (self.pending.is_some() || self.stream.is_some()) && now >= b - PTT_LEAD_NS {
            if !civ_up {
                self.pending = None;
                self.stream = None;
                qso::TX_SLOT.store(i64::MIN, core::sync::atomic::Ordering::Release);
                info!("tx: NOT SENT: the radio's CI-V does not answer, {} not keyed", self.text.as_str());
                return None;
            }
            self.keyed = true;
            self.ptt_at = Some((now, oks));
            info!("tx: PTT on {:+.0} ms from the boundary", (now - b) as f32 / 1e6);
            return Some(PTT_ON);
        }
        if self.keyed
            && let Some((t, n)) = self.ptt_at
        {
            if oks > n {
                self.ptt_at = None;
            } else if now - t > PTT_ACK_NS {
                self.ptt_at = None;
                self.pending = None;
                self.stream = None;
                self.done_at = Some(now - UNKEY_AFTER_NS);
                info!("tx: NOT SENT: the radio did not answer PTT on in 1 s: {} dropped", self.text.as_str());
            }
        }
        if self.keyed && self.stream.is_some() && now >= b + 5_000_000_000 && self.metered < 2 {
            self.metered += 1;
            return Some(if self.metered == 1 { &[0x15, 0x13] } else { &[0x15, 0x11] });
        }
        let limit = now >= tx_plan::key_limit_ns(self.slot_s);
        if self.keyed && (self.done_at.is_some_and(|t| now >= t + UNKEY_AFTER_NS) || limit) {
            if limit && (self.stream.is_some() || self.pending.is_some()) {
                info!("tx: the key limit (14 s from the boundary): the frame cut off");
            }
            self.stream = None;
            self.pending = None;
            self.keyed = false;
            qso::TX_SLOT.store(i64::MIN, core::sync::atomic::Ordering::Release);
            info!("tx: PTT off {:+.0} ms from the boundary", (now - b) as f32 / 1e6);
            return Some(PTT_OFF);
        }
        None
    }

    /// The next 20 ms of the TX stream into `pcm` when it is due at `now` (true), silence or the frame's.
    pub fn next_block(&mut self, now: i64, pcm: &mut [i16; BLOCK]) -> bool {
        let t0 = *self.t0.get_or_insert(now);
        let mut at = t0 + self.n as i64 * NS_PER_SAMPLE;
        if at > now {
            return false;
        }
        if now - at > SKIP_BEHIND_NS && self.stream.is_none() {
            let k = ((now - t0) / NS_PER_SAMPLE) as u64;
            let k = k - k % BLOCK as u64;
            self.skipped += k - self.n;
            self.n = k;
            at = t0 + self.n as i64 * NS_PER_SAMPLE;
        }
        pcm.fill(0);
        let start = tx_plan::send_start_ns(self.slot_s, BUFFER_NS);
        if self.pending.is_some() && at + BLOCK as i64 * NS_PER_SAMPLE > start {
            let f = self.pending.take().unwrap();
            match tx_plan::cut_samples(f.slot_s, BUFFER_NS, at, RATE) {
                None => {
                    info!("tx: {} came too late for its slot: not sent", f.text.as_str());
                    self.done_at = Some(now);
                }
                Some(cut) => {
                    let lead = if start > at { ((start - at) / NS_PER_SAMPLE) as usize } else { 0 };
                    let heap0 = crate::ft8::LIVE.load(core::sync::atomic::Ordering::Relaxed) / 1024;
                    let mut s = synthesize_i16_stream::<Ft8>(&f.tones, RATE, f.f0, AMPLITUDE).expect("FT8 streams");
                    let mut skip = [0i16; BLOCK];
                    let mut left = cut;
                    while left > 0 {
                        let k = left.min(BLOCK);
                        s.fill(&mut skip[..k]);
                        left -= k;
                    }
                    s.fill(&mut pcm[lead..]);
                    info!(
                        "tx: {} at {:.0} Hz from {:+.0} ms (sent {:+.0} ms from the boundary, cut {} samples); heap {} KB -> {} KB",
                        f.text.as_str(),
                        f.f0,
                        tx_plan::AUDIO_START_NS as f32 / 1e6 + cut as f32 / 8.0,
                        (at - self.slot_s * 1_000_000_000) as f32 / 1e6 + lead as f32 / 8.0,
                        cut,
                        heap0,
                        crate::ft8::LIVE.load(core::sync::atomic::Ordering::Relaxed) / 1024
                    );
                    self.stream = Some(s);
                }
            }
        } else if let Some(s) = self.stream.as_mut() {
            s.fill(pcm);
        }
        if self.stream.as_ref().is_some_and(|s| s.remaining() == 0) {
            self.stream = None;
            self.done_at = Some(at + BLOCK as i64 * NS_PER_SAMPLE);
            info!("tx: {} sent to its end", self.text.as_str());
        }
        self.n += BLOCK as u64;
        true
    }
}
