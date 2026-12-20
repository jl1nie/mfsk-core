// SPDX-License-Identifier: GPL-3.0-only
//! The FT8 side of the prototype: the heap, the FFTs `fft-extern` asks for (as `../rp2350-pico`), the slotter that turns the receiver's 8 kHz audio into
//! the cells producer's slots on the UTC grid, and the decode on core 1.
//!
//! Core 0 owns the producer while a slot is filling; at the slot's end it hands the producer to core 1 (a pointer and a flag), which searches and decodes the
//! store and hands it back. Audio that arrives meanwhile (the next slot's start) waits in `backlog` and is fed when the producer is back: one store (168 KB),
//! not two.

extern crate alloc;

use alloc::boxed::Box;
use alloc::vec::Vec;
use core::alloc::{GlobalAlloc, Layout};
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use portable_atomic::AtomicI64;

use embassy_time::Instant;
use embedded_alloc::LlffHeap as Heap;
use mfsk_core::engine::fft::{Fft, Fft16, FftPlanner, FftPlanner16};
use mfsk_core::ft8::decode_block::{
    ApContext, CellTables, CellsOptions, CellsProducer, CellsWorker, EMIT_ROWS, Found, Ft8BpScratch, Ft8Rate, GatedSearch, RETRY_MIN_SHIFT, SnrBaseline,
    candidate_ready, gain_shift_for_peak, grid_of, merge_cells_parts, rank_osd_attempts, search_cells, Claim,
};
use mfsk_core::msg::{CallsignHashTable, wsjt77::unpack77_learn};
use mfsk_core::slotgrid::{SlotEvent, SlotGrid, SlotLevel, SlotStream};
use num_complex::{Complex, Complex32};

use crate::info;

// ---- the heap ----------------------------------------------------------------------------------------------------------------

const HEAP_BYTES: usize = {
    let kb = match option_env!("HEAP_KB") {
        Some(s) => {
            let b = s.as_bytes();
            let (mut i, mut n) = (0, 0usize);
            while i < b.len() {
                n = n * 10 + (b[i] - b'0') as usize;
                i += 1;
            }
            n
        }
        // the arena the measured peak needs (368 KB of it, 2026-12-06): a build without `HEAP_KB` must run, not run out
        None => 380,
    };
    kb * 1024
};
static mut HEAP_MEM: [u8; HEAP_BYTES] = [0; HEAP_BYTES];

struct Counting {
    inner: Heap,
}
pub static LIVE: AtomicUsize = AtomicUsize::new(0);
/// What core 0 / core 1 are doing, for the out-of-heap record: 1 filling, 2 emit (core 1), 3 the closed slot waiting for core 1, 4 tail search, 5 tail decode,
/// 6 tail OSD, 7 core 0's share of an emit. And the backlog's length (samples).
pub static PHASE: AtomicUsize = AtomicUsize::new(0);
pub static BACKLOG: AtomicUsize = AtomicUsize::new(0);
/// Core 1's progress: bumped at each step of the tail (a candidate decoded, an OSD attempt run), for the report of where it is.
pub static CORE1_STEP: AtomicUsize = AtomicUsize::new(0);
/// Whether core 1 waits for the store (`true` between the emit and the tail's start).
pub static CORE1_WAITING: AtomicBool = AtomicBool::new(false);
pub static PEAK: AtomicUsize = AtomicUsize::new(0);
/// The live heap's peak in each phase (`PHASE`) since the last tail report: where the heap is at its fullest.
pub static PEAK_BY: [AtomicUsize; 10] = [const { AtomicUsize::new(0) }; 10];
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = unsafe { self.inner.alloc(l) };
        if !p.is_null() {
            let now = LIVE.fetch_add(l.size(), Ordering::Relaxed) + l.size();
            PEAK.fetch_max(now, Ordering::Relaxed);
            PEAK_BY[PHASE.load(Ordering::Relaxed).min(9)].fetch_max(now, Ordering::Relaxed);
        } else {
            // request KB (10 bits) | live KB (10) | backlog KB (8) | phase (4)
            let kb = |b: usize| (b / 1024).min(1023) as u32;
            crate::die(
                3,
                kb(l.size()) | kb(LIVE.load(Ordering::Relaxed)) << 10 | (kb(BACKLOG.load(Ordering::Relaxed) * 2).min(255)) << 20
                    | (PHASE.load(Ordering::Relaxed) as u32 & 15) << 28,
            );
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        LIVE.fetch_sub(l.size(), Ordering::Relaxed);
        unsafe { self.inner.dealloc(p, l) }
    }
}
#[global_allocator]
static ALLOC: Counting = Counting { inner: Heap::empty() };

pub fn heap_init() {
    unsafe { ALLOC.inner.init(core::ptr::addr_of_mut!(HEAP_MEM) as usize, HEAP_BYTES) };
}
pub fn heap_kb() -> usize {
    HEAP_BYTES / 1024
}

// ---- the FFTs (`../rp2350-pico/src/main.rs`: microfft for the powers of two, the 2560-point front end with an f32 inner kernel) -------------

struct F32Fft {
    len: usize,
    inverse: bool,
}
impl Fft for F32Fft {
    fn process(&self, buf: &mut [Complex32]) {
        macro_rules! run {
            ($f:path, $n:expr) => {{
                let a: &mut [Complex32; $n] = buf.try_into().expect("len");
                if self.inverse {
                    for x in a.iter_mut() {
                        x.im = -x.im;
                    }
                }
                let _ = $f(a);
                if self.inverse {
                    for x in a.iter_mut() {
                        x.im = -x.im;
                    }
                }
            }};
        }
        match self.len {
            32 => run!(microfft::complex::cfft_32, 32),
            64 => run!(microfft::complex::cfft_64, 64),
            128 => run!(microfft::complex::cfft_128, 128),
            256 => run!(microfft::complex::cfft_256, 256),
            512 => run!(microfft::complex::cfft_512, 512),
            1024 => run!(microfft::complex::cfft_1024, 1024),
            2048 => run!(microfft::complex::cfft_2048, 2048),
            4096 => run!(microfft::complex::cfft_4096, 4096),
            n => panic!("f32 FFT of length {n}"),
        }
    }
    fn len(&self) -> usize {
        self.len
    }
}
struct P32;
impl FftPlanner for P32 {
    fn plan_forward(&mut self, len: usize) -> Box<dyn Fft> {
        // microfft for the powers of two; the library's own for the rest (FT4's periodogram: 1 536 points at 8 kHz)
        if len.is_power_of_two() {
            Box::new(F32Fft { len, inverse: false })
        } else {
            mfsk_core::engine::fft::BuiltinPlanner.plan_forward(len)
        }
    }
    fn plan_inverse(&mut self, len: usize) -> Box<dyn Fft> {
        if len.is_power_of_two() {
            Box::new(F32Fft { len, inverse: true })
        } else {
            mfsk_core::engine::fft::BuiltinPlanner.plan_inverse(len)
        }
    }
}
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner() -> Box<dyn FftPlanner> {
    Box::new(P32)
}

struct F32Plan2560 {
    tw: &'static [Complex32; 2560],
}
static mut TW2560: Option<&'static [Complex32; 2560]> = None;
fn tw2560() -> &'static [Complex32; 2560] {
    unsafe {
        let slot = &mut *core::ptr::addr_of_mut!(TW2560);
        *slot.get_or_insert_with(|| Box::leak(mfsk_core::engine::dsp::fft_mixed_2560_sc16::build_twiddles()))
    }
}
#[inline]
fn round_i16(x: f32) -> i16 {
    let v = if x >= 0.0 { (x + 0.5) as i32 } else { (x - 0.5) as i32 };
    v.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}
impl Fft16 for F32Plan2560 {
    fn process(&self, buf: &mut [Complex<i16>]) {
        const N1: usize = 256;
        const N2: usize = 10;
        assert_eq!(buf.len(), 2560);
        let mut m = [Complex32::new(0.0, 0.0); 2560];
        for n2 in 0..N2 {
            let row: &mut [Complex32; N1] = (&mut m[n2 * N1..(n2 + 1) * N1]).try_into().unwrap();
            for (c, r) in buf.chunks_exact(N2).zip(row.iter_mut()) {
                let c = c[n2];
                *r = Complex32::new(c.re as f32, c.im as f32);
            }
            let _ = microfft::complex::cfft_256(row);
            for (x, w) in row.iter_mut().zip(&self.tw[n2 * N1..(n2 + 1) * N1]) {
                *x = *x * (1.0 / 256.0) * *w;
            }
        }
        let mut col = [Complex32::new(0.0, 0.0); N2];
        // the 10-point DFT's twiddles once, not 20 trig calls a column (`fft_10`: 6 us a column inlined, 228 us not; 2026-12-13)
        let w10 = mfsk_core::engine::dsp::fft_mixed_2560_sc16::twiddles_10();
        for k1 in 0..N1 {
            for (k2, c) in col.iter_mut().enumerate() {
                *c = m[k2 * N1 + k1];
            }
            mfsk_core::engine::dsp::fft_mixed_2560_sc16::fft_10_with(&mut col, &w10);
            for (k2, c) in col.iter().enumerate() {
                buf[N1 * k2 + k1] = Complex::new(round_i16(c.re), round_i16(c.im));
            }
        }
    }
    fn len(&self) -> usize {
        2560
    }
}
struct P16;
impl FftPlanner16 for P16 {
    fn plan_forward(&mut self, len: usize) -> Box<dyn Fft16> {
        // the 2 560-point front end (FT8's rows) of our own; the library's for the rest (FT4's rows at 8 kHz: 768 points)
        if len == 2560 {
            Box::new(F32Plan2560 { tw: tw2560() })
        } else {
            mfsk_core::engine::fft::BuiltinPlanner16.plan_forward(len)
        }
    }
    fn plan_inverse(&mut self, _len: usize) -> Box<dyn Fft16> {
        panic!("no inverse i16 FFT")
    }
}
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner_16() -> Box<dyn FftPlanner16> {
    Box::new(P16)
}

// ---- core 1: the decode ---------------------------------------------------------------------------------------------------------

/// The producer lent to core 1 (null while core 0 has it), the slot's UTC start (s) and the slot's end (UTC ns) for the report.
/// The store handed to core 1 for the tail (the producer given up: its 46 KB of buffers freed before the tail's search).
static JOB: core::sync::atomic::AtomicPtr<mfsk_core::ft8::decode_block::HalfDbCells> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());
static JOB_SLOT_S: AtomicI64 = AtomicI64::new(0);
static JOB_END_INSTANT_US: AtomicI64 = AtomicI64::new(0);
static DONE: AtomicBool = AtomicBool::new(false);
/// UTC (ns) minus `Instant` (ns), from SNTP: both cores' clock for the report.
pub static UTC_OFF_NS: AtomicI64 = AtomicI64::new(0);
pub fn utc_now_ns() -> i64 {
    Instant::now().as_micros() as i64 * 1_000 + UTC_OFF_NS.load(Ordering::Relaxed)
}

// ---- the AP ------------------------------------------------------------------------------------------------------------------------

/// The board's blind-CQ rung (`CellsWorker::with_blind_cq`, gated by the QSO stage in the library): `blind off` (the default), `tail` (core 1's tail only, after the emit's
/// decodes are out) or `all` (the emit on both cores and the tail), a run-time setting (`config`). Measured 2026-12-06, 20 min live with `all`: the emit's work 0.65 -> 1.44 s
/// median, done +0.55 s after the boundary (was -0.11), the tail +1.79 s (was +0.78), 28 of 79 slots dropped: it does not fit the emit on this board.
fn blind_cq() -> u8 {
    crate::config::get().blind
}

/// The operator's QSO context for the slot (`config`'s `qso`, `rp2350-pico`'s `PICO_QSO`; stage `replying`, `rogers` or `signoff`), as `mfsk-serve` runs it: the context on the
/// workers for every decode of the slot (the rung on the candidates near the partner) and the partner pass (`decode_partner`) in the tail. With `parity` set only in the slots
/// of that parity (the partner's periods).
fn qso_context(slot_s: i64) -> Option<ApContext> {
    crate::config::qso_for(slot_s).map(|q| q.ctx)
}

// A test partner is added to recorded slots off the board (`make_bench_slots.py --inject`): synthesised here, its tables (about 35 KB, rebuilt every slot without
// `std`'s cache) ran the heap out at the emit (2026-12-06).

/// Whether a decode of the slot is the partner's to the operator (`config`'s `qso`: its message begins `MYCALL PARTNER`).
fn partner_heard(out: &[(Found, &'static str, f32)]) -> bool {
    let Some(q) = crate::config::get().qso else { return false };
    let (my, his) = (q.my.as_str(), q.his.as_str());
    out.iter().any(|(d, _, _)| {
        mfsk_core::msg::wsjt77::unpack77(d.res.message77()).is_some_and(|t| {
            let mut w = t.split_whitespace();
            w.next() == Some(my) && w.next() == Some(his)
        })
    })
}

fn search() -> GatedSearch {
    CellsOptions::p0_window().search()
}

// The emit (`mfsk_core::ft8::decode_block::EMIT_ROWS`, the CoreS3's and `mfsk-serve`'s): at that many rows of the store core 1 searches the store as it is and decodes the
// candidates whose rows have all arrived (`candidate_ready`), while core 0 goes on writing the later rows; the candidates the search found that were not ready are kept for the
// tail, which decodes only them after the slot's end (the CoreS3's tail: no second search; on the host, 60 slots, 1 014 decodes against the second search's 1 019, and it does not
// hold a second search's 21 KB at the heap's peak). **Core 0 writes nothing while core 1 reads** (the CoreS3's way, `m5stack-cores3-app/src/cells_pipeline.rs`'s
// `search_busy` / `ready_busy`): from the emit's post until core 1 clears `EMIT` the audio waits in the backlog, and `Slotter::poll` feeds it afterwards. Until 2026-12-06
// core 0 went on writing the later rows meanwhile, under a `&` core 1 held, with the fill (`filled`) read live by `search_cells` and `candidate_ready`: a data race (a
// reviewer, 2026-12-06), and the search saw a fill that moved under it.
/// The producer lent for the emit (core 0 still writes its later rows) and for the tail (core 0 has given it up).
static EMIT: core::sync::atomic::AtomicPtr<CellsProducer> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());
/// Core 1 is on a slot (from its emit or its tail until it hands the producer back).
static BUSY: AtomicBool = AtomicBool::new(false);
/// The slot whose emit core 1 ran was dropped before its end (a break in the audio): core 1 skips its tail instead of waiting for a store that will not come.
static CANCEL: AtomicBool = AtomicBool::new(false);

// ---- the emit's candidates shared with core 0 --------------------------------------------------------------------------------
//
// Core 1 publishes the emit's ready candidates (`SHARED_LIST`, `SHARED_N`) and the store; both cores pull indices from `NEXT`. Core 0 decodes one candidate
// per network message it handles (`core0_help`), so its loop stalls one decode at a time (20-40 ms, inside the TCP buffer). `ACTIVE` counts core 0's
// decode in flight: it is raised before an index is taken, so core 1, finding `NEXT` past the end and `ACTIVE` 0, knows no decode is left.
type Cand = (mfsk_core::engine::sync::SyncCandidate, u8);
static SHARED_LIST: core::sync::atomic::AtomicPtr<Cand> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());
static SHARED_N: AtomicUsize = AtomicUsize::new(0);
static SHARED_STORE: core::sync::atomic::AtomicPtr<mfsk_core::ft8::decode_block::HalfDbCells> =
    core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());
static SHARED_TABLES: core::sync::atomic::AtomicPtr<CellTables> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());
static NEXT: AtomicUsize = AtomicUsize::new(0);
static ACTIVE: AtomicUsize = AtomicUsize::new(0);
/// Core 0's decodes and OSD attempts of the emit, for core 1 to merge.
static CORE0_OUT: embassy_sync::blocking_mutex::CriticalSectionMutex<
    core::cell::RefCell<Vec<(Found, f32)>>,
> = embassy_sync::blocking_mutex::CriticalSectionMutex::new(core::cell::RefCell::new(Vec::new()));
static CORE0_OSD: embassy_sync::blocking_mutex::CriticalSectionMutex<
    core::cell::RefCell<Vec<mfsk_core::ft8::decode_block::OsdAttempt>>,
> = embassy_sync::blocking_mutex::CriticalSectionMutex::new(core::cell::RefCell::new(Vec::new()));
/// The retry round's shared state: the signals decoded so far in the slot (both cores read it before a candidate and add to it after a decode), the mode, and how many
/// candidates were started (both cores).
static RETRY_MODE: AtomicBool = AtomicBool::new(false);
static RETRY_TRIED: AtomicUsize = AtomicUsize::new(0);
static RETRY_BY_CORE0: AtomicUsize = AtomicUsize::new(0);
/// The signals decoded so far in the slot, in a fixed static (not the heap: the emit's peak leaves about 10 KB, and a growing `Vec` that both cores copy per candidate ran it out,
/// 2026-12-12 22:53, `LAST RUN STOPPED: out of heap, request 3 KB, live 368 KB`). Append-only while a round runs: an entry below `RETRY_LEN` is never written again, so both
/// cores read the prefix they see without a lock.
const RETRY_CLAIM_MAX: usize = 40;
/// Taken from the heap once, at boot (`retry_claims_init`), not from `.bss`: a static of this size (3.8 KB) took the same from the core 0 stack, whose use was 29.4 of
/// 32.4 KB, and the overflow broke the allocator before the first slot (2026-12-12, `panic at llff.rs:78`, three runs).
static RETRY_PTR: core::sync::atomic::AtomicPtr<Claim> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());
static RETRY_LEN: AtomicUsize = AtomicUsize::new(0);
static RETRY_PUSH: embassy_sync::blocking_mutex::CriticalSectionMutex<()> = embassy_sync::blocking_mutex::CriticalSectionMutex::new(());

fn retry_claims_init() {
    if RETRY_PTR.load(Ordering::Acquire).is_null() {
        let mut v: Vec<Claim> = Vec::with_capacity(RETRY_CLAIM_MAX);
        let p = v.as_mut_ptr();
        core::mem::forget(v);
        RETRY_PTR.store(p, Ordering::Release);
    }
}

fn retry_claims() -> &'static [Claim] {
    let p = RETRY_PTR.load(Ordering::Acquire);
    if p.is_null() {
        return &[];
    }
    unsafe { core::slice::from_raw_parts(p, RETRY_LEN.load(Ordering::Acquire)) }
}

fn retry_claim_push(c: Claim) {
    RETRY_PUSH.lock(|_| {
        let n = RETRY_LEN.load(Ordering::Relaxed);
        let p = RETRY_PTR.load(Ordering::Acquire);
        if n < RETRY_CLAIM_MAX && !p.is_null() {
            unsafe { p.add(n).write(c) };
            RETRY_LEN.store(n + 1, Ordering::Release);
        }
    });
}
/// Core 0's staging block and BP scratch (17 KB), made at the first call and kept (freeing it after each emit left holes in the heap).
static mut CORE0_SCRATCH: Option<(Box<[[Complex32; 8]; 79]>, Box<Ft8BpScratch>)> = None;

/// Core 0's share of an emit: one candidate, if one is waiting. Called from the network loop.
pub fn core0_help() {
    let scratch = unsafe { &mut *core::ptr::addr_of_mut!(CORE0_SCRATCH) }.get_or_insert_with(|| {
        (
            alloc::vec![[Complex32::new(0.0, 0.0); 8]; 79].try_into().expect("79 x 8"),
            Box::new(Ft8BpScratch::new()),
        )
    });
    if SHARED_N.load(Ordering::Acquire) == 0 {
        return;
    }
    ACTIVE.fetch_add(1, Ordering::AcqRel);
    PHASE.store(7, Ordering::Relaxed);
    let n = SHARED_N.load(Ordering::Acquire);
    let i = NEXT.fetch_add(1, Ordering::AcqRel);
    if i >= n {
        ACTIVE.fetch_sub(1, Ordering::AcqRel);
        return;
    }
    let (list, store, tables) = (
        SHARED_LIST.load(Ordering::Acquire),
        SHARED_STORE.load(Ordering::Acquire),
        SHARED_TABLES.load(Ordering::Acquire),
    );
    let options = CellsOptions::p0_window();
    let (c, hs) = unsafe { &*list.add(i) };
    let (store, tables) = unsafe { (&*store, &*tables) };
    // no QSO context here: the context's rung runs the OSD at once, which makes its memory (`OsdWork`, about 17 KB) on this core's scratch the first time, at the emit's
    // peak (361 KB of 380): not in the budget. Core 1 holds that memory already (`reserve_osd_work`) and runs the context in its rounds and the partner pass, which tries
    // every candidate near the partner with the rung: the CoreS3's split (its partner job on core 1)
    // the blind-CQ rung in the stages it belongs to (`ApStage::allows_blind_cq`): this worker has no context to gate it by
    let slot_s = JOB_SLOT_S.load(Ordering::Relaxed);
    // the retry round (`CellsWorker::retry_round`'s loop, split over the cores): the index is consumed, the candidate skipped, when the time box is over or a decoded signal sits at it
    let retry = RETRY_MODE.load(Ordering::Acquire);
    let claims = if retry {
        if after_end_ms(slot_s) > RETRY_LIMIT_MS {
            ACTIVE.fetch_sub(1, Ordering::AcqRel);
            return;
        }
        let cl = retry_claims();
        let g = grid_of(store, c);
        if cl.iter().any(|x| x.is_at(g)) {
            ACTIVE.fetch_sub(1, Ordering::AcqRel);
            return;
        }
        RETRY_TRIED.fetch_add(1, Ordering::AcqRel);
        RETRY_BY_CORE0.fetch_add(1, Ordering::AcqRel);
        Some(cl)
    } else {
        None
    };
    let blind = blind_cq() == 2 && qso_context(slot_s).is_none_or(|c| c.allows_blind_cq());
    let mut w = CellsWorker::new(&mut scratch.0, &mut scratch.1, tables)
        .with_options(&options)
        .with_blind_cq(blind);
    if let Some(cl) = claims {
        w.set_claims_slice(cl);
    }
    let got = w.decode_candidate_hs(store, c, *hs, options.depth(), RETRY_MIN_SHIFT);
    let att = w.take_osd_attempts();
    drop(w);
    if let Some(f) = got {
        if retry {
            retry_claim_push(Claim::of(&f));
        }
        CORE0_OUT.lock(|v| v.borrow_mut().push((f, after_end_ms(slot_s))));
    }
    if !att.is_empty() {
        CORE0_OSD.lock(|v| v.borrow_mut().extend(att));
    }
    ACTIVE.fetch_sub(1, Ordering::AcqRel);
}

/// The XIP cache's counters (XIP_CTRL CTR_HIT / CTR_ACC, 0x400c_800c / 0x400c_8010; a write clears them): both cores' code and any data in flash (the bench's slots)
/// go through the one 16 KB cache. Cleared at a stage's start, read at its end: (misses, accesses).
pub(crate) fn xip_clear() {
    unsafe {
        core::ptr::write_volatile(0x400c_800c as *mut u32, 0);
        core::ptr::write_volatile(0x400c_8010 as *mut u32, 0);
    }
}
pub(crate) fn xip_read() -> (u32, u32) {
    let (hit, acc) = unsafe { (core::ptr::read_volatile(0x400c_800c as *const u32), core::ptr::read_volatile(0x400c_8010 as *const u32)) };
    (acc.saturating_sub(hit), acc)
}

fn hms(slot_s: i64) -> (i64, i64, i64) {
    ((slot_s / 3600) % 24, (slot_s / 60) % 60, slot_s % 60)
}
/// ms after the slot's end on the UTC grid (negative: before it).
fn after_end_ms(slot_s: i64) -> f32 {
    (utc_now_ns() - (slot_s + 15) * 1_000_000_000) as f32 / 1e6
}

/// The retry round of `docs/notes/CELLS_NEIGHBOUR_ERASURE_DESIGN.md` (a measurement, 2026-12-12): after the slot's results are out, the candidates that failed are decoded once more with
/// the cells the decoded signals cover read as noise. The producer is core 1's until it is given back and the next slot's audio waits in the backlog (`BACKLOG_CAP`, 1.5 s): no
/// new candidate is started after `RETRY_LIMIT_MS` after the slot's end, and the OSD of the round is capped at `RETRY_OSD_K`.
const RETRY: bool = true;
const RETRY_LIMIT_MS: f32 = 1250.0;
const RETRY_OSD_K: usize = 2;

/// Core 1's loop: an emit (if core 0 posts one), then the tail, then the producer back.
/// Core 1's FT8 loop; it returns, its memory freed, when `rx` switches to FT4 while it waits for work.
pub fn core1_loop() {
    if RETRY {
        retry_claims_init();
    }
    let tables = CellTables::new();
    let options = CellsOptions::p0_window();
    let depth = options.depth();
    let mut cs: Box<[[Complex32; 8]; 79]> = alloc::vec![[Complex32::new(0.0, 0.0); 8]; 79].try_into().expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let s = search();
    let rate = Ft8Rate::Hz8000;
    // the hashed callsigns learned from the decodes, as the CoreS3 renders: 64 entries (1.8 KB; the library's 256 are 7.2 KB, which left the heap's peak 8 KB short of
    // 380 with Wi-Fi, 2026-12-06). About the last 10 minutes of stations (the CoreS3 saw 100 in 15 minutes on 40 m): a QSO partner was heard just before
    let mut calls = CallsignHashTable::with_capacity22(64);
    let mut my_call_seen = 0u32;
    loop {
        // the emit or, if none came, the tail
        while EMIT.load(Ordering::Acquire).is_null() && JOB.load(Ordering::Acquire).is_null() {
            if crate::rx::core1_should_leave(crate::config::Proto::Ft8) {
                return;
            }
            cortex_m::asm::wfe();
        }
        // the operator's own call, for a reply that holds it as a hash (`/digit` partners)
        if let Some(c) = crate::config::take_my_call(&mut my_call_seen) {
            calls.insert(c.as_str());
        }
        let slot_s = JOB_SLOT_S.load(Ordering::Relaxed);
        let (h, m, sec) = hms(slot_s);
        let qso = qso_context(slot_s);
        let mut w = CellsWorker::new(&mut cs, &mut bp, &tables)
            .with_options(&options)
            .with_blind_cq(blind_cq() == 2)
            .with_ap_context(qso);
        w.reserve_osd_work();
        let mut out: Vec<(Found, &'static str, f32)> = Vec::new();
        // the emit's candidates that were not ready, for the tail (`None`: no emit, the tail searches)
        let mut late: Option<Vec<Cand>> = None;
        // the search's list (the first `max_cand`), kept for the retry round
        let mut all_cands: Vec<Cand> = Vec::new();
        let partner_done = false;
        let e = EMIT.load(Ordering::Acquire);
        if !e.is_null() {
            PHASE.store(2, Ordering::Relaxed);
            xip_clear();
            let t0 = Instant::now();
            let store = unsafe { (*e).store() };
            let filled_then = store.filled_rows();
            let part = search_cells(store, &s, store.carrier_bins());
            let list = merge_cells_parts(core::slice::from_ref(&part), &s, rate);
            drop(part);
            let list: Vec<Cand> = list.into_iter().take(options.max_cand).collect();
            if RETRY {
                all_cands = list.clone();
            }
            let (ready, not_ready): (Vec<Cand>, Vec<Cand>) = list.into_iter().partition(|(c, _)| candidate_ready(store, c));
            late = Some(not_ready);
            // the ready candidates shared with core 0, pulled from one counter
            NEXT.store(0, Ordering::Release);
            SHARED_STORE.store(store as *const _ as *mut _, Ordering::Release);
            SHARED_TABLES.store(&tables as *const _ as *mut _, Ordering::Release);
            SHARED_LIST.store(ready.as_ptr() as *mut _, Ordering::Release);
            SHARED_N.store(ready.len(), Ordering::Release);
            let mut mine = 0usize;
            loop {
                let i = NEXT.fetch_add(1, Ordering::AcqRel);
                if i >= ready.len() {
                    break;
                }
                mine += 1;
                let (c, hs) = &ready[i];
                if let Some(f) = w.decode_candidate_hs(store, c, *hs, depth, RETRY_MIN_SHIFT) {
                    out.push((f, "emit", after_end_ms(slot_s)));
                }
            }
            // core 0's decode in flight, if any
            while ACTIVE.load(Ordering::Acquire) != 0 {}
            SHARED_N.store(0, Ordering::Release);
            for (f, at) in CORE0_OUT.lock(|v| core::mem::take(&mut *v.borrow_mut())) {
                out.push((f, "emit0", at));
            }
            // no partner pass here: at the emit it took 260-280 ms in a slot without the partner (every pass of the stage, the OSD in each) and put the emit past the
            // boundary in 3 of 10 slots (2026-12-06, the bench at -18..-24 dB); the context in the rounds decodes the partner where the pass would (host, the same slots:
            // the same 180 decodes with and without the pass). It runs in the tail, only when the partner was not heard
            //
            // The context in the rounds keeps its OSD (the rung at -24 dB needs it: without, the host lost that partner). Its cost, the bench at -18..-24 dB, 10 slots: the
            // emit before the boundary in 9, one heavy slot (many failing candidates near the partner) +0.09 s (1 006 ms against 685 without the context); the
            // partner in every slot the host decodes it, at the emit. Kept as it is (the user, 2026-12-06: one heavy slot is acceptable)
            // the emit's end taken and the producer given back before any line is logged: a line waits for room in the log pipe (with `DUMP` it is often full, more so
            // when the host reads slowly), and that wait was in the emit's time and held the tail back (2026-12-06: +110 ms on every slot of a bench run beside a gate)
            // the QSO machines (`qso.rs`): the emit's messages to this station get the SNR of the store's baseline (the staircase figure is 0-15 dB off), before the
            // store goes back; the texts are kept for the decision below
            let mut texts: Vec<(usize, alloc::string::String)> = Vec::new();
            let mut base: Option<SnrBaseline> = None;
            for (i, (f, _, _)) in out.iter_mut().enumerate() {
                if let Some(t) = unpack77_learn(f.res.message77(), &mut calls) {
                    if crate::qso::to_me(&t) {
                        base.get_or_insert_with(|| SnrBaseline::new(store, &tables)).apply(store, &tables, f);
                    }
                    texts.push((i, t));
                }
            }
            drop(base);
            let (emit_ms, done_ms, n_ready) = ((Instant::now() - t0).as_micros() as f32 / 1000.0, after_end_ms(slot_s), ready.len());
            let (emit_miss, emit_acc) = xip_read();
            drop(ready);
            EMIT.store(core::ptr::null_mut(), Ordering::Release);
            for (i, t) in &texts {
                let d = &out[*i].0.res;
                crate::qso::decoded(slot_s, t, d.snr_db, d.freq_hz, d.dt_sec, true);
                // the emit's decodes are the window path's: the web list shows them as such
                crate::web::push(crate::web::utc_of_slot(slot_s), d.snr_db, d.dt_sec, d.freq_hz, t, false);
            }
            drop(texts);
            crate::qso::slot_done(slot_s, false);
            info!(
                "emit: {} ready candidates ({} left for the tail), core 1 took {}",
                n_ready,
                late.as_ref().map_or(0, |l| l.len()),
                mine
            );
            info!(
                "slot {:02}{:02}{:02} emit at row {}: {} decodes in {:.0} ms, done {:+.0} ms after the slot's end; XIP {} misses of {} accesses",
                h, m, sec, filled_then, out.len(), emit_ms, done_ms, emit_miss, emit_acc
            );
        }
        // the tail: wait for the producer, complete
        CORE1_WAITING.store(true, Ordering::Relaxed);
        let p = loop {
            let p = JOB.load(Ordering::Acquire);
            if !p.is_null() || CANCEL.load(Ordering::Acquire) {
                break p;
            }
            cortex_m::asm::wfe();
        };
        CORE1_WAITING.store(false, Ordering::Relaxed);
        if p.is_null() {
            // the slot was dropped: nothing to finish
            CANCEL.store(false, Ordering::Release);
            drop(w);
            PHASE.store(1, Ordering::Relaxed);
            BUSY.store(false, Ordering::Release);
            continue;
        }
        if blind_cq() == 1 {
            w = w.with_blind_cq(true);
        }
        xip_clear();
        let t0 = Instant::now();
        let live_tail = LIVE.load(Ordering::Relaxed);
        PHASE.store(4, Ordering::Relaxed);
        let store = unsafe { &*p };
        // the emit's late candidates, or with no emit the search of the whole store
        let searched = late.is_none();
        let cands: Vec<Cand> = match late.take() {
            Some(l) => l,
            None => {
                let part = search_cells(store, &s, store.carrier_bins());
                merge_cells_parts(core::slice::from_ref(&part), &s, rate).into_iter().take(options.max_cand).collect()
            }
        };
        if RETRY && searched {
            all_cands = cands.clone();
        }
        PHASE.store(5, Ordering::Relaxed);
        let t_search = Instant::now();
        for (c, hs) in &cands {
            CORE1_STEP.fetch_add(1, Ordering::Relaxed);
            if let Some(f) = w.decode_candidate_hs(store, c, *hs, depth, RETRY_MIN_SHIFT) {
                out.push((f, "tail", after_end_ms(slot_s)));
            }
        }
        if qso.is_some() && !partner_done && !partner_heard(&out) {
            let mut got = Vec::new();
            w.decode_partner(store, depth, RETRY_MIN_SHIFT, &mut got);
            for f in got {
                out.push((f, "partner", after_end_ms(slot_s)));
            }
        }
        let t_dec = Instant::now();
        if let mfsk_core::ft8::decode_block::OsdOptions::Capped { k, .. } = options.osd {
            PHASE.store(6, Ordering::Relaxed);
            let mut a = w.take_osd_attempts();
            a.extend(CORE0_OSD.lock(|v| core::mem::take(&mut *v.borrow_mut())));
            rank_osd_attempts(&mut a, k);
            for x in &a {
                CORE1_STEP.fetch_add(1, Ordering::Relaxed);
                if let Some(f) = w.run_osd_attempt(store, x, depth) {
                    out.push((f, "osd", after_end_ms(slot_s)));
                }
            }
        }
        drop(w);
        let (tail_miss, tail_acc) = xip_read();
        // phase 8: the SNR, phase 9: the rendering and the lines (for the heap's peak by phase)
        PHASE.store(8, Ordering::Relaxed);
        // the SNR from the complete store (`SnrBaseline`, as `decode_block_cells_with` and the CoreS3 report it)
        let base = SnrBaseline::new(store, &tables);
        for (f, _, _) in out.iter_mut() {
            base.apply(store, &tables, f);
        }
        let n_emit = out.iter().filter(|o| o.1.starts_with("emit")).count();
        info!(
            "slot {:02}{:02}{:02}: {} decodes ({} at the emit), tail {:.0} ms ({} {} candidates decoded in {:.0} after {:.0} ms, OSD {:.0}), done {:+.0} ms after the slot's end; heap {} KB at the tail's start, backlog {} KB, peak {} KB (by phase 0-9: {}); XIP {} misses of {} accesses",
            h,
            m,
            sec,
            out.len(),
            n_emit,
            (Instant::now() - t0).as_micros() as f32 / 1000.0,
            cands.len(),
            if searched { "searched" } else { "late" },
            (t_dec - t_search).as_micros() as f32 / 1000.0,
            (t_search - t0).as_micros() as f32 / 1000.0,
            (Instant::now() - t_dec).as_micros() as f32 / 1000.0,
            after_end_ms(slot_s),
            live_tail / 1024,
            BACKLOG.load(Ordering::Relaxed) * 2 / 1024,
            PEAK.load(Ordering::Relaxed) / 1024,
            PeakBy,
            tail_miss,
            tail_acc
        );
        PHASE.store(9, Ordering::Relaxed);
        // duplicates by the whole message (77 bits, one a byte): a later one takes an earlier one's place when it has no more hard errors and an SNR more than 3 dB
        // higher (the library's rule, `cells_flow.rs` `keep_stronger`), not the first kept (a strong signal's 100 Hz copies decode too, and the emit's two cores and
        // the tail meet them in any order; 2026-12-06, the board's own transmission reported at a copy's place, +2 dB for +29)
        let mut keep: Vec<usize> = Vec::with_capacity(out.len());
        for (i, (f, _, _)) in out.iter().enumerate() {
            match keep.iter().position(|&j| out[j].0.res.message77() == f.res.message77()) {
                // a clean decode (5 hard errors at most) needs only the 3 dB: a strong transmission's own place had 1 to its copies' 0 (the library's `CLEAN_HARD_ERRORS`)
                Some(p) if (f.res.hard_errors <= out[keep[p]].0.res.hard_errors || f.res.hard_errors <= 5) && f.res.snr_db > out[keep[p]].0.res.snr_db + 3.0 => keep[p] = i,
                Some(_) => {}
                None => keep.push(i),
            }
        }
        for &i in &keep {
            let (f, place, at) = &out[i];
            let d = &f.res;
            if let Some(t) = unpack77_learn(d.message77(), &mut calls) {
                // SNR, DT, frequency, ms after the slot's end, the place and the pass that decoded it (`_p12` the blind-CQ rung, `_p5`..`_p11` the QSO's), the message
                info!("D {:02}{:02}{:02} {:+3.0} {:+5.1} {:4.0} {:+6.0} {}_p{} {}", h, m, sec, d.snr_db, d.dt_sec, d.freq_hz, at, place, d.pass, t.as_str());
                // the stations with the slot's SNR; the tail's own decodes to the QSO machines (the emit's went at the emit)
                crate::qso::decoded(slot_s, &t, d.snr_db, d.freq_hz, d.dt_sec, !place.starts_with("emit"));
                // the emit's went to the web list at the emit (above); the tail's own are the late path's
                if !place.starts_with("emit") {
                    crate::web::push(crate::web::utc_of_slot(slot_s), d.snr_db, d.dt_sec, d.freq_hz, &t, true);
                }
            }
        }
        crate::qso::slot_done(slot_s, true);
        // the retry round: measured, logged and listed; its decodes are not given to the QSO machines (they come after the slot's results)
        if RETRY && !all_cands.is_empty() && after_end_ms(slot_s) < RETRY_LIMIT_MS {
            let t_r = Instant::now();
            let at_start = after_end_ms(slot_s);
            let mut w2 = CellsWorker::new(&mut cs, &mut bp, &tables).with_options(&options);
            w2.reserve_osd_work();
            let mut added: Vec<Found> = Vec::new();
            // the claims: every signal decoded in the slot so far; both cores read the list before a candidate and add their decodes to it
            RETRY_LEN.store(0, Ordering::Release);
            for &i in &keep {
                retry_claim_push(Claim::of(&out[i].0));
            }
            let eligible = {
                let cl = retry_claims();
                all_cands.iter().filter(|(c, _)| !cl.iter().any(|x| x.is_at(grid_of(store, c)))).count()
            };
            RETRY_TRIED.store(0, Ordering::Relaxed);
            RETRY_BY_CORE0.store(0, Ordering::Relaxed);
            NEXT.store(0, Ordering::Release);
            SHARED_STORE.store(store as *const _ as *mut _, Ordering::Release);
            SHARED_TABLES.store(&tables as *const _ as *mut _, Ordering::Release);
            SHARED_LIST.store(all_cands.as_ptr() as *mut _, Ordering::Release);
            SHARED_N.store(all_cands.len(), Ordering::Release);
            RETRY_MODE.store(true, Ordering::Release);
            loop {
                let i = NEXT.fetch_add(1, Ordering::AcqRel);
                if i >= all_cands.len() || after_end_ms(slot_s) > RETRY_LIMIT_MS {
                    break;
                }
                let (c, hs) = &all_cands[i];
                let cl = retry_claims();
                if cl.iter().any(|x| x.is_at(grid_of(store, c))) {
                    continue;
                }
                RETRY_TRIED.fetch_add(1, Ordering::AcqRel);
                w2.set_claims_slice(cl);
                if let Some(f) = w2.decode_candidate_hs(store, c, *hs, depth, RETRY_MIN_SHIFT) {
                    retry_claim_push(Claim::of(&f));
                    added.push(f);
                }
            }
            // core 0's decode in flight, if any
            while ACTIVE.load(Ordering::Acquire) != 0 {}
            SHARED_N.store(0, Ordering::Release);
            RETRY_MODE.store(false, Ordering::Release);
            for (f, _) in CORE0_OUT.lock(|v| core::mem::take(&mut *v.borrow_mut())) {
                added.push(f);
            }
            // the OSD of the round's failed attempts (both cores'), `RETRY_OSD_K` of them, while the time box allows, with every claim
            let mut att = w2.take_osd_attempts();
            att.extend(CORE0_OSD.lock(|v| core::mem::take(&mut *v.borrow_mut())));
            rank_osd_attempts(&mut att, RETRY_OSD_K);
            w2.set_claims_slice(retry_claims());
            for x in att.iter().take(RETRY_OSD_K) {
                if after_end_ms(slot_s) > RETRY_LIMIT_MS + 100.0 {
                    break;
                }
                if let Some(f) = w2.run_osd_attempt(store, x, depth) {
                    added.push(f);
                }
            }
            w2.set_claims_slice(&[]);
            drop(w2);
            // the same message twice, or one the slot already has: the first kept
            let mut uniq: Vec<Found> = Vec::new();
            for f in added.drain(..) {
                if keep.iter().all(|&i| out[i].0.res.message77() != f.res.message77()) && uniq.iter().all(|u| u.res.message77() != f.res.message77()) {
                    uniq.push(f);
                }
            }
            let added = uniq;
            let st_tried = RETRY_TRIED.load(Ordering::Relaxed);
            let st_stopped = st_tried < eligible;
            let st_by0 = RETRY_BY_CORE0.load(Ordering::Relaxed);
            let t_end = after_end_ms(slot_s);
            let mut added = added;
            for f in added.iter_mut() {
                base.apply(store, &tables, f);
            }
            info!(
                "retry {:02}{:02}{:02}: {} of {} candidates tried{} ({} by core 0), {} new decodes, {:.0} ms (from {:+.0} to {:+.0} ms after the slot's end); peak {} KB",
                h,
                m,
                sec,
                st_tried,
                eligible,
                if st_stopped { " (stopped at the limit)" } else { "" },
                st_by0,
                added.len(),
                (Instant::now() - t_r).as_micros() as f32 / 1000.0,
                at_start,
                t_end,
                PEAK.load(Ordering::Relaxed) / 1024
            );
            for f in &added {
                let d = &f.res;
                if let Some(t) = unpack77_learn(d.message77(), &mut calls) {
                    info!("D {:02}{:02}{:02} {:+3.0} {:+5.1} {:4.0} {:+6.0} retry_p{} {}", h, m, sec, d.snr_db, d.dt_sec, d.freq_hz, t_end, d.pass, t.as_str());
                    crate::web::push(crate::web::utc_of_slot(slot_s), d.snr_db, d.dt_sec, d.freq_hz, &t, true);
                }
            }
        }
        PHASE.store(1, Ordering::Relaxed);
        JOB.store(core::ptr::null_mut(), Ordering::Release);
        BUSY.store(false, Ordering::Release);
        DONE.store(true, Ordering::Release);
        cortex_m::asm::sev();
    }
}

// ---- core 0: the slotter --------------------------------------------------------------------------------------------------------
//
// The heap (2026-12-06): the first prototype made a producer a slot (store 168 KB + buffers 46 KB), gave the store to core 1 for the tail and made a new producer
// when the tail was done, and freed core 0's 17 KB scratch after each emit. After 11 slots the tail's search asked for 21 KB with 302 KB live in a 380 KB arena and
// got none: the free space was there, not in one piece. Now the large blocks are made once and kept: one producer, `restart`ed each slot and lent to core 1 for the
// tail (core 0's audio waits in the backlog meanwhile), core 0's scratch kept, the backlog a fixed buffer. What is made and freed each slot is core 1's search and
// its lists, and small vectors.

/// The audio that may wait for the producer while core 1 has it, for the emit or the tail: 1.5 s (24 KB). The emit measured 0.59-1.29 s (10 300 samples at most) and
/// the tail +0.62 to +0.82 s after the slot's end. More drops the slot.
const BACKLOG_CAP: usize = 12_000;

/// Core 1 is reading the producer's store for an emit: core 0 does not write it.
fn emit_busy() -> bool {
    !EMIT.load(Ordering::Acquire).is_null()
}

/// The slot being filled.
struct OpenSlot {
    /// Its UTC start, s.
    b_s: i64,
    /// Its gain (receiver audio to `i16`) and the peak it is expected to have at it ([`SlotLevel`]).
    gain: f32,
    peak: i32,
    /// The producer was restarted for it (else its audio waits in the backlog for the producer to come back).
    started: bool,
    /// Its emit was posted (or skipped: core 1 was busy).
    emitted: bool,
    /// This station transmits in it (`qso::keyed_slot`): its audio is our own, nothing of it is decoded.
    skip: bool,
    /// The backlog overflowed: it is dropped at its close.
    overflowed: bool,
}

/// The 8 kHz audio cut into 15 s slots on the UTC grid as it arrives (the library's [`SlotStream`]: each slot on its own boundary, the anchor followed as it moves, the
/// overlap replayed), levelled per parity ([`SlotLevel`]) and fed to the producer.
pub struct Slotter {
    /// Made at the first slot, kept for good.
    producer: Option<Box<CellsProducer>>,
    /// The producer is with core 1 for a closed slot's tail (from the close until core 1 is done): `Some(slot)`; `handed` once core 1 has it.
    lent: Option<i64>,
    handed: bool,
    stream: Option<SlotStream<f32>>,
    level: SlotLevel,
    slot: Option<OpenSlot>,
    /// The producer's window (`advance_window`), its first sample's index in the slot.
    win: Vec<i16>,
    first: usize,
    /// Samples that arrived while core 1 had the producer (fixed capacity, never grown).
    backlog: Vec<i16>,
    /// A slot that closed while core 1 was on its emit (its UTC start, s): its last samples are `backlog[..split]` (the next slot's follow them), fed and the slot
    /// lent for the tail once the emit is done.
    closing: Option<i64>,
    split: usize,
    /// The next audio index expected (a jump is a break: the slot is dropped).
    next_k: Option<u64>,
    /// A new stream began (`new_stream`): the next audio restarts the cutting.
    fresh: bool,
    /// The stream's samples are at the decoder's scale (`new_stream`): no level.
    fixed: bool,
    pub slots_done: u32,
    pub slots_dropped: u32,
    /// Our own transmissions' slots, not decoded.
    pub slots_skipped: u32,
    pub emits: u32,
}

impl Slotter {
    pub fn new() -> Self {
        Self {
            producer: None,
            lent: None,
            handed: false,
            // 64 samples (8 ms, 256 B) kept to replay: 400 ppm of a 15 s slot is 6 ms, so a slot whose boundary falls back by the clock's slew still opens on it; with
            // none any move of the anchor later skipped a whole slot (a reviewer, 2026-12-06). The library's `OVERLAP_SAMPLES` (2 400 `f32`, 9.6 KB) is for 300 s slots
            stream: Some(SlotStream::new(SlotGrid::new(15_000_000_000, 8_000), 0, 64)),
            level: SlotLevel::new(8_000),
            slot: None,
            win: Vec::with_capacity(3_200 + 2_560 + 800),
            first: 0,
            backlog: Vec::with_capacity(BACKLOG_CAP),
            closing: None,
            split: 0,
            next_k: None,
            fresh: false,
            fixed: false,
            slots_done: 0,
            slots_dropped: 0,
            slots_skipped: 0,
            emits: 0,
        }
    }

    /// Nothing with core 1 and no closed slot waiting: the slotter may be dropped (`rx`'s switch).
    pub fn idle(&self) -> bool {
        self.lent.is_none() && self.closing.is_none() && !BUSY.load(Ordering::Acquire)
    }

    /// The closed slot's store to core 1 once its emit is done; core 1's tail done: the producer back, restarted for the open slot and the backlog fed.
    pub fn poll(&mut self) {
        // the emit done: the audio that waited for it goes to the producer (a slot closed meanwhile: its rest, its last rows, and the store lent for the tail)
        if !emit_busy() && self.lent.is_none() {
            if let Some(b_s) = self.closing.take() {
                let mut b = core::mem::take(&mut self.backlog);
                self.advance(&b[..self.split]);
                b.drain(..self.split);
                self.backlog = b;
                self.split = 0;
                BACKLOG.store(self.backlog.len(), Ordering::Relaxed);
                self.lend_closed(b_s);
            } else if !self.backlog.is_empty() && self.slot.as_ref().is_some_and(|o| o.started && !o.overflowed) {
                self.feed_backlog();
            }
        }
        self.handoff();
        // a slot that opened while core 1 still read the producer for a dropped slot's emit: started once it is done
        if self.lent.is_none()
            && self.closing.is_none()
            && !emit_busy()
            && self.slot.as_ref().is_some_and(|o| !o.started && !o.overflowed)
        {
            self.start();
            self.feed_backlog();
        }
        if self.handed && JOB.load(Ordering::Acquire).is_null() && DONE.swap(false, Ordering::Acquire) {
            self.lent = None;
            self.handed = false;
            if self.slot.as_ref().is_some_and(|o| !o.overflowed) {
                self.start();
                self.feed_backlog();
            } else {
                self.backlog.clear();
                BACKLOG.store(0, Ordering::Relaxed);
            }
        }
    }

    /// The backlog to the producer, up to an emit it posts (the rest waits for that emit).
    fn feed_backlog(&mut self) {
        let mut b = core::mem::take(&mut self.backlog);
        let used = self.feed_producer(&b);
        b.drain(..used);
        self.backlog = b;
        BACKLOG.store(self.backlog.len(), Ordering::Relaxed);
    }

    /// What the slotter holds, for the report: `p` a producer, `c` a closed slot waiting for core 1, `j` the producer with core 1, `b<n>` the backlog's samples.
    pub fn state(&self) -> heapless_state::State {
        heapless_state::State(self.producer.is_some(), self.lent.is_some() && !self.handed, self.handed, self.backlog.len())
    }

    /// The producer (made once) restarted for the open slot with the gain shift of the peak its level expects.
    fn start(&mut self) {
        let Some(o) = self.slot.as_mut() else { return };
        let shift = gain_shift_for_peak(o.peak.max(1));
        match self.producer.as_mut() {
            Some(p) => p.restart(shift),
            None => self.producer = Some(Box::new(CellsProducer::new(Ft8Rate::Hz8000, &search(), shift).expect("8 kHz"))),
        }
        o.started = true;
        self.win.clear();
        self.first = 0;
    }

    /// The producer lent to core 1 for the tail once core 1 no longer reads it for the emit.
    fn handoff(&mut self) {
        let Some(b_s) = self.lent else { return };
        if self.handed || !EMIT.load(Ordering::Acquire).is_null() || !JOB.load(Ordering::Acquire).is_null() {
            return;
        }
        let p = self.producer.as_ref().expect("lent");
        JOB_SLOT_S.store(b_s, Ordering::Relaxed);
        BUSY.store(true, Ordering::Release);
        self.handed = true;
        JOB.store(p.store() as *const _ as *mut _, Ordering::Release);
        cortex_m::asm::sev();
    }

    /// The open slot is lost (a break in the audio, no clock): nothing of it goes on.
    fn drop_open(&mut self) {
        if let Some(o) = self.slot.take() {
            if o.emitted && BUSY.load(Ordering::Acquire) && self.lent.is_none() {
                // core 1 is on this slot's emit and would wait for its tail
                CANCEL.store(true, Ordering::Release);
                cortex_m::asm::sev();
            }
            self.slots_dropped += 1;
            self.level.abandon();
            // a closed slot's rest, if one waits, is kept
            self.backlog.truncate(if self.closing.is_some() { self.split } else { 0 });
            BACKLOG.store(self.backlog.len(), Ordering::Relaxed);
        }
    }

    /// A new stream (a reconnection, a new dial, the other source): its audio indices start again, so the open slot is not one recording; the next `push` starts
    /// the cutting afresh. `fixed`: the stream's samples are already at the decoder's scale (an Icom radio's 16-bit PCM, its level set by the radio's AGC): gain 1
    /// and the FFT's headroom for full scale, nothing learned or predicted; otherwise (a SpyServer's IQ, any scale) the level is learned again (2 s) per parity.
    pub fn new_stream(&mut self, fixed: bool) {
        self.drop_open();
        self.next_k = None;
        self.fresh = true;
        self.fixed = fixed;
        // the level is the stream's: a SpyServer's audio and an Icom radio's PCM differ by orders of magnitude, and the gain kept from the other one made every
        // sample 0 for a slot of each parity after a switch (2026-12-06)
        self.level = SlotLevel::new(8_000);
    }

    /// Audio from the receiver: `k0` the index of `audio[0]` (8 kHz), `anchor` the UTC (ns) of index 0 (`IqReceiver::utc_of_audio_at(0, ..)`).
    pub fn push(&mut self, k0: u64, audio: &[f32], anchor: Option<i64>) {
        if core::mem::take(&mut self.fresh) {
            self.stream.as_mut().unwrap().restart(k0);
        } else if self.next_k.is_some_and(|k| k != k0) {
            // a break in the audio (lost IQ): the open slot is not one recording
            self.drop_open();
            self.stream.as_mut().unwrap().restart(k0);
        }
        self.next_k = Some(k0 + audio.len() as u64);
        // no slot before two seconds of audio have set the level, or without a clock (a slot open then is lost: its emit, if posted, is cancelled)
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
                // a fixed level: gain 1 and the headroom of a full-scale peak (a +29 dB signal that came up in a slot after a quiet one of its parity overflowed the
                // headroom the level had predicted and was not decoded, 2026-12-06: the board's own transmission into a dummy load); else the parity's level
                let (gain, peak) = if self.fixed { (1.0, 32_767) } else { self.level.open(slot).expect("the level is ready") };
                let skip = crate::qso::keyed_slot(slot * 15);
                if skip {
                    let (h, m, s) = hms(slot * 15);
                    info!("slot {:02}{:02}{:02}: not decoded (this station transmits in it)", h, m, s);
                }
                self.slot = Some(OpenSlot {
                    b_s: slot * 15,
                    gain,
                    peak,
                    started: false,
                    emitted: false,
                    // a transmitted slot is never started: the conditions that start one look at `overflowed`
                    overflowed: skip,
                    skip,
                });
                self.backlog.truncate(if self.closing.is_some() { self.split } else { 0 });
                // the producer for this slot unless core 1 still has it, for a tail or an emit, or a closed slot's rest waits (then the audio waits in the backlog)
                if !skip && self.lent.is_none() && !emit_busy() && self.closing.is_none() {
                    self.start();
                }
            }
            SlotEvent::Samples { offset, samples, .. } => {
                for (n, part) in samples.chunks(512).enumerate() {
                    self.take_samples(offset + 512 * n, part);
                }
            }
            SlotEvent::Close { .. } => self.close(),
            _ => {}
        }
    }

    /// Up to 512 samples of the open slot from `offset` on, on the stack (no allocation per message): levelled, dumped, fed or kept.
    fn take_samples(&mut self, offset: usize, audio: &[f32]) {
        let Some(o) = self.slot.as_ref() else { return };
        if o.skip {
            return;
        }
        let (gain, b_s) = (o.gain, o.b_s);
        let n = audio.len();
        let mut buf = [0i16; 512];
        let block = &mut buf[..n];
        for (v, &x) in block.iter_mut().zip(audio) {
            *v = libm::roundf(x * gain).clamp(-32_768.0, 32_767.0) as i16;
        }
        if !self.fixed {
            self.level.observe(block);
        }
        crate::dump_audio(b_s, offset, block);
        let started = self.slot.as_ref().is_some_and(|o| o.started);
        if started && self.backlog.is_empty() && !emit_busy() {
            let used = self.feed_producer(block);
            // an emit was posted in this block: the rest waits for it
            self.backlog.extend_from_slice(&block[used..]);
        } else if self.backlog.len() + n <= BACKLOG_CAP {
            self.backlog.extend_from_slice(block);
        } else {
            // the emit or the tail took too long: this slot is lost (its start is not in the backlog any more; a closed slot's rest before it is kept)
            self.backlog.truncate(if self.closing.is_some() { self.split } else { 0 });
            if let Some(o) = self.slot.as_mut() {
                o.overflowed = true;
            }
        }
        BACKLOG.store(self.backlog.len(), Ordering::Relaxed);
    }

    /// The producer's window over `block` (no emit: a closed slot's rest).
    fn advance(&mut self, block: &[i16]) {
        let Some(p) = self.producer.as_mut() else { return };
        for c in block.chunks(800) {
            self.win.extend_from_slice(c);
            let arrived = self.first + self.win.len();
            p.advance_window(&self.win, self.first);
            let keep = p.first_needed().clamp(self.first, arrived);
            if keep - self.first >= 2_560 {
                self.win.drain(..keep - self.first);
                self.first = keep;
            }
        }
    }

    /// The open slot's `block` to the producer until the emit is posted: returns how many samples went in (the rest waits for the emit).
    fn feed_producer(&mut self, block: &[i16]) -> usize {
        let mut used = 0;
        for c in block.chunks(800) {
            if self.producer.is_none() {
                return used;
            }
            self.advance(c);
            used += c.len();
            let p = self.producer.as_mut().unwrap();
            // the emit: core 1 reads the rows written so far, and nothing is written until it is done
            if let Some(o) = self.slot.as_mut()
                && !o.emitted
                && p.store().filled_rows() >= EMIT_ROWS
            {
                o.emitted = true;
                if !BUSY.load(Ordering::Acquire) {
                    JOB_SLOT_S.store(o.b_s, Ordering::Relaxed);
                    BUSY.store(true, Ordering::Release);
                    let raw: *mut CellsProducer = &mut **p;
                    EMIT.store(raw, Ordering::Release);
                    cortex_m::asm::sev();
                    self.emits += 1;
                    return used;
                }
            }
        }
        used
    }

    /// The slot is complete: the producer goes to core 1 once its emit is done (`handoff`); a slot not wholly in the producer is dropped.
    fn close(&mut self) {
        let Some(o) = self.slot.take() else { return };
        self.level.close();
        if o.skip {
            self.slots_skipped += 1;
            return;
        }
        if o.started && !o.overflowed && self.lent.is_none() && self.closing.is_none() && !self.backlog.is_empty() {
            if emit_busy() {
                // core 1 is still on this slot's emit: its rest goes in when that is done (`poll`); the next slot's audio queues behind it
                self.closing = Some(o.b_s);
                self.split = self.backlog.len();
                JOB_END_INSTANT_US.store(Instant::now().as_micros() as i64, Ordering::Relaxed);
                return;
            }
            // the emit is done and `poll` has not fed its backlog yet
            self.feed_backlog();
        }
        if !o.started || !self.backlog.is_empty() || o.overflowed || self.lent.is_some() {
            self.slots_dropped += 1;
            self.backlog.clear();
            BACKLOG.store(0, Ordering::Relaxed);
            return;
        }
        JOB_END_INSTANT_US.store(Instant::now().as_micros() as i64, Ordering::Relaxed);
        self.lend_closed(o.b_s);
    }

    /// A closed slot whose audio is all in the producer: its last rows, and the store lent to core 1 for the tail.
    fn lend_closed(&mut self, b_s: i64) {
        let p = self.producer.as_mut().unwrap();
        p.finish_window(&self.win, self.first);
        self.win.clear();
        self.first = 0;
        self.lent = Some(b_s);
        PHASE.store(3, Ordering::Relaxed);
        self.slots_done += 1;
        self.handoff();
    }
}

pub mod heapless_state {
    pub struct State(pub bool, pub bool, pub bool, pub usize);
    impl core::fmt::Display for State {
        fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
            write!(f, "p{} c{} j{} b{}", self.0 as u8, self.1 as u8, self.2 as u8, self.3)
        }
    }
}

/// The phases' heap peaks (KB) since the last report, reset as printed.
struct PeakBy;
impl core::fmt::Display for PeakBy {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        for (i, p) in PEAK_BY.iter().enumerate() {
            write!(f, "{}{}", if i > 0 { " " } else { "" }, p.swap(LIVE.load(Ordering::Relaxed), Ordering::Relaxed) / 1024)?;
        }
        Ok(())
    }
}
