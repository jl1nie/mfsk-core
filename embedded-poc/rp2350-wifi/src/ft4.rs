// SPDX-License-Identifier: GPL-3.0-only
//! FT4 on the Pico 2 W: the library's FT4 cells flow at 8 kHz (`mfsk_core::ft4::cells`, `Ft4Rate::Hz8000`), as `mfsk-core/examples/pico_ft4.rs` models it on the host
//! (the same decodes as `decode_slot_at` on the WSJT-X sample and 250 `ft4_mult` scenes; heap peak 254 KB median, 268 at most, with the host's FFTs).
//!
//! Core 0 (`Slotter`): the 8 kHz audio cut into 7.5 s slots on the UTC grid (`SlotStream`), levelled (fixed for an Icom radio's PCM, per parity otherwise), and
//! written into one slot buffer made once, the store's rows (`Ft4CellsProducer::advance`) and the SNR periodogram (`Ft4SavgBuilder`) on the way. The capture
//! **closes at 6.775 s** ([`CLOSE`], the CoreS3's `CAPTURE_CLOSE_SAMPLES`): the frames end at 5.54 s + DT, and on the host model closing there decodes the same as the
//! whole slot (250 scenes and the WSJT-X sample). Then the job goes to core 1 (`core1_loop`): the search, each candidate through the worker reading the slot
//! buffer (`Ft4Audio`), the lines. While core 1 has the buffer and the store, the next slot's first samples wait in the backlog ([`BACKLOG_CAP`]).

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use embassy_sync::blocking_mutex::CriticalSectionMutex;
use embassy_time::Instant;
use mfsk_core::engine::ft4_coarse::{Ft4SavgBuilder, Ft4SnrProfile};
use mfsk_core::ft4::cells::{Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, Ft4Rate, ft4_gain_shift_for_peak, search};
use mfsk_core::msg::{CallsignHashTable, wsjt77::unpack77_learn};
use mfsk_core::slotgrid::{SlotEvent, SlotGrid, SlotLevel, SlotStream};

use crate::ft8::{LIVE, PEAK, PHASE};
use crate::info;

const RATE: Ft4Rate = Ft4Rate::Hz8000;
/// One FT4 period.
pub const SLOT_NS: i64 = 7_500_000_000;
/// The capture closes after this many samples of the slot: 6.775 s at 8 kHz.
pub const CLOSE: usize = 54_200;
/// The candidates a slot decodes (`ft4cand N`, read at each slot): the preset's 30 by default. On the host, 24 loses 0.9 % of the decodes and 20 2.3 %
/// (250 `ft4_mult` scenes, all in the crowded ones), and the time goes down with the count.
pub static MAX_CAND: AtomicUsize = AtomicUsize::new(30);
/// The next slot's samples that may wait while core 1 decodes: 1.5 s (24 KB). More drops that slot.
const BACKLOG_CAP: usize = 12_000;

/// A closed slot for core 1: its buffer and store (core 0 does not touch them until `DONE`), its SNR profile, when it started and closed.
struct Job {
    audio: *const i16,
    len: usize,
    producer: *const Ft4CellsProducer,
    snr: Option<Ft4SnrProfile>,
    slot: i64,
    closed_us: i64,
}
// the pointers are core 0's buffer and producer, lent to core 1 until it sets `DONE`
unsafe impl Send for Job {}
static JOB: CriticalSectionMutex<RefCell<Option<Job>>> = CriticalSectionMutex::new(RefCell::new(None));
static BUSY: AtomicBool = AtomicBool::new(false);
static DONE: AtomicBool = AtomicBool::new(false);

/// The candidates shared with core 0 while core 1 decodes them (`Slotter::poll` takes one at a time): the list, the slot's audio, the SNR profile.
#[derive(Clone, Copy)]
struct Shared {
    cands: *const mfsk_core::ft4::cells::Ft4CellsCand,
    audio: *const i16,
    len: usize,
    snr: *const Option<Ft4SnrProfile>,
}
unsafe impl Send for Shared {}
static SHARED: CriticalSectionMutex<core::cell::Cell<Option<Shared>>> = CriticalSectionMutex::new(core::cell::Cell::new(None));
static SHARED_N: AtomicUsize = AtomicUsize::new(0);
static NEXT: AtomicUsize = AtomicUsize::new(0);
static ACTIVE: AtomicUsize = AtomicUsize::new(0);
/// Core 0's decodes of the shared candidates.
static CORE0_OUT: CriticalSectionMutex<RefCell<Vec<mfsk_core::engine::frame::DecodeResult>>> = CriticalSectionMutex::new(RefCell::new(Vec::new()));

/// UTC (s, tenths) of slot `slot` (7.5 s each).
fn hms(slot: i64) -> (i64, i64, i64, i64) {
    let ms = slot * 7_500;
    let d = (ms / 1000).rem_euclid(86_400);
    (d / 3600, d / 60 % 60, d % 60, ms % 1000 / 100)
}

struct Open {
    slot: i64,
    gain: f32,
    peak: i32,
    started: bool,
    closed: bool,
    lost: bool,
}

pub struct Slotter {
    stream: Option<SlotStream<f32>>,
    level: SlotLevel,
    fixed: bool,
    fresh: bool,
    next_k: Option<u64>,
    /// The slot's audio from its start, `CLOSE` at most (made once).
    buf: Vec<i16>,
    producer: Option<Box<Ft4CellsProducer>>,
    savg: Option<Ft4SavgBuilder>,
    open: Option<Open>,
    /// Core 1 has the buffer and the store.
    lent: bool,
    backlog: Vec<i16>,
    /// Core 0's worker for the shared candidates, made with the slotter (not at a decode's peak).
    helper: Ft4CellsWorker,
    pub slots_done: u32,
    pub slots_dropped: u32,
}

impl Slotter {
    pub fn new() -> Self {
        Self {
            stream: Some(SlotStream::new(SlotGrid::new(SLOT_NS, 8_000), 0, 64)),
            level: SlotLevel::new(8_000),
            fixed: false,
            fresh: false,
            next_k: None,
            buf: Vec::with_capacity(CLOSE),
            producer: None,
            savg: None,
            open: None,
            lent: false,
            backlog: Vec::with_capacity(BACKLOG_CAP),
            helper: Ft4CellsWorker::new(&Ft4CellsOptions::p0_for(RATE)),
            slots_done: 0,
            slots_dropped: 0,
        }
    }

    /// A new stream: as `ft8::Slotter::new_stream` (`fixed`: an Icom radio's PCM, gain 1 and full-scale headroom).
    pub fn new_stream(&mut self, fixed: bool) {
        self.drop_open();
        self.next_k = None;
        self.fresh = true;
        self.fixed = fixed;
        self.level = SlotLevel::new(8_000);
    }

    fn drop_open(&mut self) {
        if let Some(o) = self.open.take() {
            if !o.closed {
                self.slots_dropped += 1;
                self.level.abandon();
            }
        }
        self.backlog.clear();
    }

    /// One of the shared candidates on core 0, if core 1 is decoding a slot (a candidate is 25-70 ms: the loop goes on between them).
    fn help(&mut self) {
        if SHARED_N.load(Ordering::Acquire) == 0 {
            return;
        }
        ACTIVE.fetch_add(1, Ordering::AcqRel);
        let n = SHARED_N.load(Ordering::Acquire);
        let i = NEXT.fetch_add(1, Ordering::AcqRel);
        if i < n
            && let Some(sh) = SHARED.lock(|c| c.get())
        {
            let (c, mut audio, snr) = unsafe { (&*sh.cands.add(i), core::slice::from_raw_parts(sh.audio, sh.len), &*sh.snr) };
            if let Some(r) = self.helper.decode_candidate_from(&mut audio, c, snr.as_ref()) {
                CORE0_OUT.lock(|v| v.borrow_mut().push(r));
            }
        }
        ACTIVE.fetch_sub(1, Ordering::AcqRel);
    }

    /// Core 1 done: the buffer and the store back, the open slot started and its waiting samples fed. Meanwhile, a candidate of core 1's.
    pub fn poll(&mut self) {
        self.help();
        if self.lent && DONE.swap(false, Ordering::AcqRel) {
            self.lent = false;
            if self.open.as_ref().is_some_and(|o| !o.started && !o.lost) {
                self.start();
                let b = core::mem::take(&mut self.backlog);
                self.take(&b);
                self.backlog = b;
                self.backlog.clear();
            } else {
                self.backlog.clear();
            }
        }
    }

    /// Core 1 has nothing of this slotter's: it may be dropped (`rx`'s switch).
    pub fn idle(&self) -> bool {
        !self.lent && !BUSY.load(Ordering::Acquire)
    }

    pub fn state(&self) -> heapless_state::State {
        heapless_state::State(self.producer.is_some(), self.lent, self.backlog.len())
    }

    /// The open slot's capture begins: the buffer emptied, the producer restarted at the slot's gain shift, a periodogram for it.
    fn start(&mut self) {
        let Some(o) = self.open.as_mut() else { return };
        let shift = ft4_gain_shift_for_peak(o.peak.max(1));
        match self.producer.as_mut() {
            Some(p) => p.restart(shift),
            None => self.producer = Some(Box::new(Ft4CellsProducer::new_at(RATE, CLOSE, shift))),
        }
        self.buf.clear();
        self.savg = Some(Ft4SavgBuilder::with_nsps(RATE.nsps(), CLOSE));
        o.started = true;
    }

    /// Audio from the receiver, as `ft8::Slotter::push`.
    pub fn push(&mut self, k0: u64, audio: &[f32], anchor: Option<i64>) {
        if core::mem::take(&mut self.fresh) {
            self.stream.as_mut().unwrap().restart(k0);
        } else if self.next_k.is_some_and(|k| k != k0) {
            self.drop_open();
            self.stream.as_mut().unwrap().restart(k0);
        }
        self.next_k = Some(k0 + audio.len() as u64);
        if !(self.fixed || self.level.warm_up(audio)) || anchor.is_none() {
            self.drop_open();
            self.stream.as_mut().unwrap().restart(k0 + audio.len() as u64);
            return;
        }
        let mut st = self.stream.take().unwrap();
        st.feed(anchor, audio, |ev| self.on_event(ev));
        self.stream = Some(st);
    }

    fn on_event(&mut self, ev: SlotEvent<'_, f32>) {
        match ev {
            SlotEvent::Open { slot, .. } => {
                let (gain, peak) = if self.fixed { (1.0, 32_767) } else { self.level.open(slot).expect("the level is ready") };
                self.open = Some(Open { slot, gain, peak, started: false, closed: false, lost: false });
                self.backlog.clear();
                if !self.lent {
                    self.start();
                }
            }
            SlotEvent::Samples { samples, .. } => {
                for part in samples.chunks(512) {
                    let Some(o) = self.open.as_ref() else { return };
                    if o.closed || o.lost {
                        return;
                    }
                    let gain = o.gain;
                    let mut b = [0i16; 512];
                    let block = &mut b[..part.len()];
                    for (v, &x) in block.iter_mut().zip(part) {
                        *v = libm::roundf(x * gain).clamp(-32_768.0, 32_767.0) as i16;
                    }
                    if !self.fixed {
                        self.level.observe(block);
                    }
                    if self.lent {
                        if self.backlog.len() + block.len() <= BACKLOG_CAP {
                            self.backlog.extend_from_slice(block);
                        } else if let Some(o) = self.open.as_mut() {
                            // core 1 took too long: this slot's start is gone
                            o.lost = true;
                            self.backlog.clear();
                        }
                    } else {
                        let blk: [i16; 512] = b;
                        self.take(&blk[..part.len()]);
                    }
                }
            }
            SlotEvent::Close { .. } => {
                self.level.close();
                if let Some(o) = self.open.take()
                    && !o.closed
                {
                    // the slot ended before its capture closed (a short stream) or it was lost: nothing decoded
                    self.slots_dropped += 1;
                }
            }
            _ => {}
        }
    }

    /// The open slot's `block` into the buffer, the store and the periodogram; the capture closed at `CLOSE` samples.
    fn take(&mut self, block: &[i16]) {
        let Some(o) = self.open.as_ref() else { return };
        if !o.started || o.closed {
            return;
        }
        let n = block.len().min(CLOSE - self.buf.len());
        let block = &block[..n];
        PHASE.store(1, Ordering::Relaxed);
        self.buf.extend_from_slice(block);
        if let Some(p) = self.producer.as_mut() {
            p.advance(&self.buf, self.buf.len());
        }
        if let Some(s) = self.savg.as_mut() {
            s.push(block);
        }
        if self.buf.len() == CLOSE {
            self.close_capture();
        }
    }

    /// The capture's end: the store's last rows, the SNR profile, and the job to core 1.
    fn close_capture(&mut self) {
        let Some(o) = self.open.as_mut() else { return };
        o.closed = true;
        let slot = o.slot;
        let p = self.producer.as_mut().expect("started");
        p.finish(&self.buf);
        let snr = self.savg.take().and_then(|s| Ft4SnrProfile::new(&s.finish(), 100.0, 3_000.0));
        if BUSY.load(Ordering::Acquire) {
            // core 1 still on the previous slot (cannot be: it was lent until DONE)
            self.slots_dropped += 1;
            return;
        }
        BUSY.store(true, Ordering::Release);
        self.lent = true;
        self.slots_done += 1;
        let job = Job { audio: self.buf.as_ptr(), len: self.buf.len(), producer: &**p as *const _, snr, slot, closed_us: Instant::now().as_micros() as i64 };
        JOB.lock(|j| *j.borrow_mut() = Some(job));
        cortex_m::asm::sev();
    }
}

/// Core 1: each closed slot's search and decode. The worker (its DFT scratch, 20 KB) is made once. Returns, its memory freed, when `rx` switches to FT8
/// while it waits for work.
pub fn core1_loop() {
    let opts = Ft4CellsOptions::p0_for(RATE);
    let mut worker = Ft4CellsWorker::new(&opts);
    let mut calls = CallsignHashTable::with_capacity22(64);
    let mut my_call_seen = 0u32;
    loop {
        let job = loop {
            if let Some(j) = JOB.lock(|j| j.borrow_mut().take()) {
                break j;
            }
            if crate::rx::core1_should_leave(crate::config::Proto::Ft4) {
                return;
            }
            cortex_m::asm::wfe();
        };
        // the operator's own call, for a reply that holds it as a hash (`/digit` partners)
        if let Some(c) = crate::config::take_my_call(&mut my_call_seen) {
            calls.insert(c.as_str());
        }
        let t0 = Instant::now();
        let live0 = LIVE.load(Ordering::Relaxed);
        let mut audio: &[i16] = unsafe { core::slice::from_raw_parts(job.audio, job.len) };
        let store = unsafe { (*job.producer).store() };
        PHASE.store(2, Ordering::Relaxed);
        let cands = search(store, MAX_CAND.load(Ordering::Relaxed));
        let t_search = Instant::now();
        PHASE.store(5, Ordering::Relaxed);
        let mut out: Vec<(mfsk_core::engine::frame::DecodeResult, i64)> = Vec::new();
        // a candidate's time, by whether it decoded (the ladder ran to a message) or not (the sync gate, or the ladder without a message)
        let (mut t_hit, mut n_hit, mut t_miss, mut n_miss) = (0u64, 0u32, 0u64, 0u32);
        crate::ft8::xip_clear();
        // the candidates shared with core 0 through one counter (`Slotter::help`), as the FT8 emit's
        SHARED.lock(|c| c.set(Some(Shared { cands: cands.as_ptr(), audio: job.audio, len: job.len, snr: &job.snr })));
        NEXT.store(0, Ordering::Release);
        SHARED_N.store(cands.len(), Ordering::Release);
        loop {
            let i = NEXT.fetch_add(1, Ordering::AcqRel);
            if i >= cands.len() {
                break;
            }
            let c = &cands[i];
            let tc = Instant::now();
            let r = worker.decode_candidate_from(&mut audio, c, job.snr.as_ref());
            let us = (Instant::now() - tc).as_micros();
            if r.is_some() {
                (t_hit, n_hit) = (t_hit + us, n_hit + 1);
            } else {
                (t_miss, n_miss) = (t_miss + us, n_miss + 1);
            }
            if let Some(r) = r
                && !out.iter().any(|(o, _)| o.info == r.info)
            {
                out.push((r, (crate::ft8::utc_now_ns() - (job.slot * SLOT_NS + SLOT_NS)) / 1_000_000));
            }
        }
        // core 0's candidate in flight, then its decodes
        while ACTIVE.load(Ordering::Acquire) != 0 {}
        SHARED_N.store(0, Ordering::Release);
        SHARED.lock(|c| c.set(None));
        let n_core0 = CORE0_OUT.lock(|v| {
            let got = core::mem::take(&mut *v.borrow_mut());
            let n = got.len();
            for r in got {
                if !out.iter().any(|(o, _)| o.info == r.info) {
                    out.push((r, (crate::ft8::utc_now_ns() - (job.slot * SLOT_NS + SLOT_NS)) / 1_000_000));
                }
            }
            n
        });
        let t_dec = Instant::now();
        let (xip_miss, xip_acc) = crate::ft8::xip_read();
        let n_cand = cands.len();
        drop(cands);
        // the buffer and the store back to core 0 before any line (a line may wait for the log pipe)
        let done_after_end = (crate::ft8::utc_now_ns() - (job.slot * SLOT_NS + SLOT_NS)) / 1_000_000;
        let done_after_close = (Instant::now().as_micros() as i64 - job.closed_us) / 1000;
        PHASE.store(9, Ordering::Relaxed);
        let (h, m, s, t) = hms(job.slot);
        let mut lines: Vec<(alloc::string::String, f32, f32, f32, i64, u8)> = Vec::new();
        for (r, at) in &out {
            if let Some(text) = unpack77_learn(&r.info[..77], &mut calls) {
                lines.push((text, r.snr_db, r.dt_sec, r.freq_hz, *at, r.pass));
            }
        }
        drop(out);
        BUSY.store(false, Ordering::Release);
        DONE.store(true, Ordering::Release);
        cortex_m::asm::sev();
        for (text, snr, dt, f, at, pass) in &lines {
            info!("D {:02}{:02}{:02} {:+3.0} {:+5.2} {:4.0} {:+6} ft4_p{} {}", h, m, s, snr, dt, f, at, pass, text.as_str());
            crate::web::push(h as u32 * 3600 + m as u32 * 60 + s as u32, *snr, *dt, *f, text.as_str(), false);
        }
        info!(
            "slot {:02}{:02}{:02}: {} decodes (0 at the emit), {:02}{:02}{:02}.{} FT4: {} candidates, search {} ms, decode {} ms, done {:+} ms after the slot's end ({:+} ms after the close); heap {} KB at the job, peak {} KB",
            h,
            m,
            s,
            lines.len(),
            h,
            m,
            s,
            t,
            n_cand,
            (t_search - t0).as_millis(),
            (t_dec - t_search).as_millis(),
            done_after_end,
            done_after_close,
            live0 / 1024,
            PEAK.load(Ordering::Relaxed) / 1024
        );
        info!(
            "ft4 candidates on core 1: {} decoded, {:.1} ms each; {} not, {:.1} ms each; core 0 decoded {}; XIP {} misses of {} accesses",
            n_hit,
            t_hit as f32 / 1000.0 / n_hit.max(1) as f32,
            n_miss,
            t_miss as f32 / 1000.0 / n_miss.max(1) as f32,
            n_core0,
            xip_miss,
            xip_acc
        );
        PHASE.store(0, Ordering::Relaxed);
    }
}

pub mod heapless_state {
    pub struct State(pub bool, pub bool, pub usize);
    impl core::fmt::Display for State {
        fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
            write!(f, "ft4 p{} j{} b{}", self.0 as u8, self.1 as u8, self.2)
        }
    }
}
