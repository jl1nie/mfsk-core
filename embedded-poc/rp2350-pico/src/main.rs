// SPDX-License-Identifier: GPL-3.0-only
//! The FT8 cells flow's window path (`CellsOptions::p0_window()`) on a real Pico 2 W: the RP2350's Cortex-M33 at 150 MHz, one core, 512 KB of SRAM.
//! The same flow as `../rp2350-qemu` (that crate counts instructions under QEMU; this one takes **time** on the board): the slot (`qso3_busy`, 8 kHz
//! `i16`, in flash) is fed in 800-sample blocks to `CellsProducer::advance_window`, then the search, the candidates (BP), the deferred OSD pass and,
//! with `PICO_QSO` set at build time, the QSO partner pass. Each stage is timed with TIMER0 (1 us). The code runs from flash through the 16 KB XIP cache.
//!
//! The report is kept in RAM and sent over USB CDC each time the host writes a byte to the port (the decode runs before USB is up, so nothing
//! competes with it).
#![no_std]
#![no_main]

extern crate alloc;

use alloc::boxed::Box;
use alloc::string::String;
use alloc::vec::Vec;
use core::alloc::{GlobalAlloc, Layout};
use core::fmt::Write as _;
use core::sync::atomic::{AtomicUsize, Ordering};

use embedded_alloc::LlffHeap as Heap;
use mfsk_core::engine::fft::{Fft, Fft16, FftPlanner, FftPlanner16};
use mfsk_core::ft8::decode_block::{
    ApContext, ApStage, CellTables, CellsOptions, CellsProducer, CellsWorker, Ft8BpScratch,
    Ft8Rate, GatedSearch, gain_shift_for_peak, merge_cells_parts, rank_osd_attempts, search_cells,
};
use mfsk_core::msg::wsjt77::unpack77;
use num_complex::{Complex, Complex32};
use rp235x_hal::{self as hal, Clock, pac};
use usb_device::{class_prelude::UsbBusAllocator, prelude::*};
use usbd_serial::SerialPort;

#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

const XTAL_FREQ_HZ: u32 = 12_000_000;

/// `PICO_HEAP_KB` at build time (default 360).
const HEAP_BYTES: usize = {
    let kb = match option_env!("PICO_HEAP_KB") {
        Some(s) => {
            let b = s.as_bytes();
            let (mut i, mut n) = (0, 0usize);
            while i < b.len() {
                n = n * 10 + (b[i] - b'0') as usize;
                i += 1;
            }
            n
        }
        None => 360,
    };
    kb * 1024
};
static mut HEAP_MEM: [u8; HEAP_BYTES] = [0; HEAP_BYTES];

struct Counting {
    inner: Heap,
}
static LIVE: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = unsafe { self.inner.alloc(l) };
        if !p.is_null() {
            let now = LIVE.fetch_add(l.size(), Ordering::Relaxed) + l.size();
            PEAK.fetch_max(now, Ordering::Relaxed);
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        LIVE.fetch_sub(l.size(), Ordering::Relaxed);
        unsafe { self.inner.dealloc(p, l) }
    }
}
#[global_allocator]
static ALLOC: Counting = Counting {
    inner: Heap::empty(),
};

// ---- the FFTs `fft-extern` asks for (as `rp2350-qemu`: microfft f32; the 2560-point front end with an f32 inner kernel) ---------------------

struct F32Fft {
    len: usize,
    inverse: bool,
    /// a length that is not a power of two (`band_bb`'s 960-point frame, ...): the mixed-radix transform below
    mixed: Option<MixedFft>,
}

/// A mixed-radix (4, 2, 3, 5, then any prime) decimation-in-time FFT, recursive and out of place into the caller's buffer: for the lengths microfft does not
/// take. Twiddles in f64 then rounded. Unscaled, as rustfft; the inverse is the conjugate transform.
struct MixedFft {
    n: usize,
    factors: Vec<usize>,
    tw: Vec<Complex32>,
}
impl MixedFft {
    fn new(n: usize) -> Self {
        let mut factors = Vec::new();
        let mut m = n;
        for p in [4usize, 2, 3, 5] {
            while m % p == 0 {
                factors.push(p);
                m /= p;
            }
        }
        let mut p = 7;
        while m > 1 {
            while m % p == 0 {
                factors.push(p);
                m /= p;
            }
            p += 2;
        }
        let tw = (0..n)
            .map(|k| {
                let a = -2.0 * core::f64::consts::PI * k as f64 / n as f64;
                Complex32::new(libm::cos(a) as f32, libm::sin(a) as f32)
            })
            .collect();
        Self { n, factors, tw }
    }
    fn process(&self, buf: &mut [Complex32], inverse: bool) {
        let mut x: Vec<Complex32> = buf.to_vec();
        if inverse {
            for c in x.iter_mut() {
                c.im = -c.im;
            }
        }
        self.rec(&x, 1, buf, self.n, 0);
        if inverse {
            for c in buf.iter_mut() {
                c.im = -c.im;
            }
        }
        x.clear();
    }
    fn rec(&self, x: &[Complex32], stride: usize, out: &mut [Complex32], n: usize, fi: usize) {
        if n == 1 {
            out[0] = x[0];
            return;
        }
        let p = self.factors[fi];
        let m = n / p;
        for q in 0..p {
            self.rec(&x[q * stride..], stride * p, &mut out[q * m..(q + 1) * m], m, fi + 1);
        }
        let step = self.n / n; // w_n^j = tw[j * step]
        let mut t = [Complex32::new(0.0, 0.0); 16];
        for k in 0..m {
            for q in 0..p {
                let v = out[q * m + k];
                t[q] = if q == 0 { v } else { v * self.tw[(q * k * step) % self.n] };
            }
            match p {
                2 => {
                    out[k] = t[0] + t[1];
                    out[k + m] = t[0] - t[1];
                }
                4 => {
                    let (a0, a1) = (t[0] + t[2], t[0] - t[2]);
                    let (b0, b1) = (t[1] + t[3], t[1] - t[3]);
                    let b1j = Complex32::new(b1.im, -b1.re); // -j * b1
                    out[k] = a0 + b0;
                    out[k + m] = a1 + b1j;
                    out[k + 2 * m] = a0 - b0;
                    out[k + 3 * m] = a1 - b1j;
                }
                _ => {
                    let sp = self.n / p;
                    for r in 0..p {
                        let mut acc = t[0];
                        for q in 1..p {
                            acc += t[q] * self.tw[((q * r) % p) * sp];
                        }
                        out[k + r * m] = acc;
                    }
                }
            }
        }
    }
}
/// FFT time and calls by length (the band run's breakdown): `[len, calls, us]` for up to 8 lengths.
static FFT_STATS: [[AtomicUsize; 3]; 8] = [const { [const { AtomicUsize::new(0) }, const { AtomicUsize::new(0) }, const { AtomicUsize::new(0) }] }; 8];
fn timer_us() -> u32 {
    unsafe { (*pac::TIMER0::ptr()).timerawl().read().bits() }
}
fn fft_stat(len: usize, us: u32) {
    for e in &FFT_STATS {
        let l = e[0].load(Ordering::Relaxed);
        if l == len || l == 0 {
            e[0].store(len, Ordering::Relaxed);
            e[1].fetch_add(1, Ordering::Relaxed);
            e[2].fetch_add(us as usize, Ordering::Relaxed);
            return;
        }
    }
}
fn fft_stats_take(log: &mut String) {
    for e in &FFT_STATS {
        let l = e[0].swap(0, Ordering::Relaxed);
        if l != 0 {
            let (c, us) = (e[1].swap(0, Ordering::Relaxed), e[2].swap(0, Ordering::Relaxed));
            let _ = writeln!(log, "  f32 FFT {}: {} calls, {:.1} ms ({:.1} us each)", l, c, us as f32 / 1000.0, us as f32 / c.max(1) as f32);
        }
    }
}

impl Fft for F32Fft {
    fn process(&self, buf: &mut [Complex32]) {
        let t0 = timer_us();
        self.process_inner(buf);
        fft_stat(self.len, timer_us().wrapping_sub(t0));
    }
    fn len(&self) -> usize {
        self.len
    }
}
impl F32Fft {
    fn process_inner(&self, buf: &mut [Complex32]) {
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
            _ => self.mixed.as_ref().expect("plan").process(buf, self.inverse),
        }
    }
}
struct P32;
impl FftPlanner for P32 {
    fn plan_forward(&mut self, len: usize) -> Box<dyn Fft> {
        Box::new(F32Fft {
            len,
            inverse: false,
            mixed: (!len.is_power_of_two() || len > 4096).then(|| MixedFft::new(len)),
        })
    }
    fn plan_inverse(&mut self, len: usize) -> Box<dyn Fft> {
        Box::new(F32Fft {
            len,
            inverse: true,
            mixed: (!len.is_power_of_two() || len > 4096).then(|| MixedFft::new(len)),
        })
    }
}
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner() -> Box<dyn FftPlanner> {
    Box::new(P32)
}

struct F32Plan2560 {
    tw: Box<[Complex32; 2560]>,
}
#[inline]
fn round_i16(x: f32) -> i16 {
    let v = if x >= 0.0 {
        (x + 0.5) as i32
    } else {
        (x - 0.5) as i32
    };
    v.clamp(i16::MIN as i32, i16::MAX as i32) as i16
}
impl Fft16 for F32Plan2560 {
    fn process(&self, buf: &mut [Complex<i16>]) {
        const N1: usize = 256;
        const N2: usize = 10;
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
        for k1 in 0..N1 {
            for (k2, c) in col.iter_mut().enumerate() {
                *c = m[k2 * N1 + k1];
            }
            mfsk_core::engine::dsp::fft_mixed_2560_sc16::fft_10(&mut col);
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
        assert_eq!(len, 2560);
        Box::new(F32Plan2560 {
            tw: mfsk_core::engine::dsp::fft_mixed_2560_sc16::build_twiddles(),
        })
    }
    fn plan_inverse(&mut self, _len: usize) -> Box<dyn Fft16> {
        panic!("no inverse i16 FFT")
    }
}
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner_16() -> Box<dyn FftPlanner16> {
    Box::new(P16)
}

// ---- the run ---------------------------------------------------------------------------------------------------------------

static SLOT: &[u8] = include_bytes!("../qso3_busy_8k.raw");

fn qso_context() -> Option<ApContext> {
    let s = option_env!("PICO_QSO")?;
    let f: Vec<&str> = s.split_whitespace().collect();
    let stage = match f[2] {
        "replying" => ApStage::Replying,
        "rogers" => ApStage::Rogers,
        _ => ApStage::Signoff,
    };
    ApContext::new(f[0], f[1], stage, f[3].parse().unwrap(), f[4].parse().unwrap())
}

fn now_us(t: &hal::Timer<hal::timer::CopyableTimer0>) -> u64 {
    t.get_counter().ticks()
}

/// The XIP cache's hit and access counters (XIP_CTRL CTR_HIT / CTR_ACC, 0x400c_800c / 0x400c_8010; a write clears them): code **and** the slot's data in flash go through it.
fn xip_clear() {
    unsafe {
        core::ptr::write_volatile(0x400c_800c as *mut u32, 0);
        core::ptr::write_volatile(0x400c_8010 as *mut u32, 0);
    }
}
fn xip_read() -> (u32, u32) {
    unsafe { (core::ptr::read_volatile(0x400c_800c as *const u32), core::ptr::read_volatile(0x400c_8010 as *const u32)) }
}

/// The cost of an XIP cache miss: 65 536 reads of a word at 8-byte steps (the cache line) over 512 KB of flash past the image (erased: 0xFF) and the same
/// over SRAM, timed; the QMI's window-0 timing / read format / read command, as the boot ROM left them.
#[allow(dead_code)]
fn xip_miss_bench(t: &hal::Timer<hal::timer::CopyableTimer0>, log: &mut String) {
    let rd = |a: usize| unsafe { core::ptr::read_volatile(a as *const u32) };
    let (timing, rfmt, rcmd) = (rd(0x400d_000c), rd(0x400d_0010), rd(0x400d_0014));
    let _ = writeln!(log, "QMI M0_TIMING {:#010x} M0_RFMT {:#010x} M0_RCMD {:#010x}", timing, rfmt, rcmd);
    let mut acc = 0u32;
    for (name, base, step) in [("flash, 8-byte steps", 0x1020_0000usize, 8usize), ("flash, 4-byte steps", 0x1028_0000, 4), ("SRAM, 8-byte steps", core::ptr::addr_of!(HEAP_MEM) as usize, 8)] {
        let n = 65_536usize.min(if step == 4 { 131_072 } else { 65_536 });
        let t0 = t.get_counter().ticks();
        for i in 0..n {
            acc = acc.wrapping_add(rd(base + i * step));
        }
        let us = t.get_counter().ticks() - t0;
        let _ = writeln!(log, "read {} words, {}: {} us, {:.1} ns a read", n, name, us, us as f32 * 1000.0 / n as f32);
    }
    let _ = writeln!(log, "(check {})", acc);
}

// ---- core 1 ---------------------------------------------------------------------------------------------------------------

/// A job for core 1: a closure over core 0's stack frame, run with core 1's own staging block and BP scratch. Core 0 waits for it (`Core1::wait`) before the frame
/// it borrows from ends, so the `'static` it is cast to never outlives what it points at.
type Job = dyn FnMut(&mut [[Complex32; 8]; 79], &mut Ft8BpScratch);
static mut JOB: Option<*mut Job> = None;
static CORE1_STACK: hal::multicore::Stack<{ 32 * 1024 / 4 }> = hal::multicore::Stack::new();

fn core1_main() {
    let pac = unsafe { pac::Peripherals::steal() };
    let mut sio = hal::Sio::new(pac.SIO);
    let mut cs: Box<[[Complex32; 8]; 79]> = alloc::vec![[Complex32::new(0.0, 0.0); 8]; 79].try_into().expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    loop {
        let _ = sio.fifo.read_blocking();
        cortex_m::asm::dmb();
        let j = unsafe { (*core::ptr::addr_of_mut!(JOB)).take().unwrap() };
        unsafe { (*j)(&mut cs, &mut bp) };
        cortex_m::asm::dmb();
        sio.fifo.write_blocking(1);
    }
}

struct Core1<'a> {
    fifo: &'a mut hal::sio::SioFifo,
}
impl Core1<'_> {
    fn start<'f>(&mut self, f: &mut (dyn FnMut(&mut [[Complex32; 8]; 79], &mut Ft8BpScratch) + 'f)) {
        let p: *mut (dyn FnMut(&mut [[Complex32; 8]; 79], &mut Ft8BpScratch) + 'f) = f;
        let p: *mut Job = unsafe { core::mem::transmute(p) };
        unsafe { *core::ptr::addr_of_mut!(JOB) = Some(p) };
        cortex_m::asm::dmb();
        self.fifo.write_blocking(0);
    }
    fn wait(&mut self) {
        let _ = self.fifo.read_blocking();
        cortex_m::asm::dmb();
    }
}

/// One slot through the window path; the times of its stages (us) and what it decoded go into `log`.
fn run_slot(t: &hal::Timer<hal::timer::CopyableTimer0>, log: &mut String, dual: Option<&mut Core1>) {
    let n_samples = SLOT.len() / 2;
    let slot = |i: usize| i16::from_le_bytes([SLOT[2 * i], SLOT[2 * i + 1]]);
    let base = LIVE.load(Ordering::Relaxed);
    PEAK.store(base, Ordering::Relaxed);
    let t0 = now_us(t);
    let peak_abs = (0..n_samples).map(|i| (slot(i) as i32).abs()).max().unwrap_or(0);
    let options = CellsOptions::p0_window();
    let search = GatedSearch::new(200.0, 3000.0, 1.3, 30usize.max(options.max_cand));
    let rate = Ft8Rate::Hz8000;
    let mut producer = CellsProducer::new(rate, &search, gain_shift_for_peak(peak_abs)).expect("8 kHz");
    let t_peak = now_us(t);
    // the producer, block by block as the audio would arrive; the largest block's time is what a real-time feed must keep under 100 ms
    xip_clear();
    let mut win: Vec<i16> = Vec::with_capacity(3_200 + 2_560 + 800);
    let (mut first, mut arrived) = (0usize, 0usize);
    let mut block_max = 0u64;
    while arrived < n_samples {
        let tb = now_us(t);
        let n = 800.min(n_samples - arrived);
        win.extend((arrived..arrived + n).map(slot));
        arrived += n;
        producer.advance_window(&win, first);
        let keep = producer.first_needed().clamp(first, arrived);
        if keep - first >= 2_560 {
            win.drain(..keep - first);
            first = keep;
        }
        block_max = block_max.max(now_us(t) - tb);
    }
    producer.finish_window(&win, first);
    drop(win);
    let t_prod = now_us(t);
    let xip_prod = xip_read();
    xip_clear();
    let store = producer.into_store();
    if let Some(c1) = dual {
        return run_dual(t, log, c1, store, &search, &options, t0, t_peak, t_prod, block_max, base, xip_prod);
    }
    let part = search_cells(&store, &search, store.carrier_bins());
    let list = merge_cells_parts(core::slice::from_ref(&part), &search, rate);
    let t_search = now_us(t);
    let tables = CellTables::new();
    let mut cs: Box<[[Complex32; 8]; 79]> = alloc::vec![[Complex32::new(0.0, 0.0); 8]; 79].try_into().expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let qso = qso_context();
    let mut worker = CellsWorker::new(&mut cs, &mut bp, &tables).with_options(&options).with_ap_context(qso.clone().filter(|_| option_env!("PICO_QSO_ROUNDS") != Some("0")));
    worker.reserve_osd_work();
    let depth = options.depth();
    let t_ready = now_us(t);
    let mut out: Vec<mfsk_core::ft8::decode::DecodeResult> = Vec::new();
    let n_cand = list.len().min(options.max_cand);
    for (c, hs) in list.into_iter().take(options.max_cand) {
        if let Some(f) = worker.decode_candidate_hs(&store, &c, hs, depth, 0.25) {
            out.push(f.res);
        }
    }
    let t_cand = now_us(t);
    let (mut queued, mut osd_got) = (0, 0);
    if let mfsk_core::ft8::decode_block::OsdOptions::Capped { k, .. } = options.osd {
        let mut attempts = worker.take_osd_attempts();
        queued = attempts.len();
        rank_osd_attempts(&mut attempts, k);
        for a in &attempts {
            if let Some(f) = worker.run_osd_attempt(&store, a, depth) {
                out.push(f.res);
                osd_got += 1;
            }
        }
    }
    let t_osd = now_us(t);
    let mut partner = 0;
    if qso.is_some() {
        worker.set_ap_context(qso.clone());
        let mut got = Vec::new();
        partner = worker.decode_partner(&store, depth, 0.25, &mut got);
        for f in got {
            if !out.iter().any(|d| d.message77() == f.res.message77()) {
                out.push(f.res);
            }
        }
    }
    let t_end = now_us(t);
    let xip_post = xip_read();
    let peak = PEAK.load(Ordering::Relaxed) - base;
    let ms = |a: u64, b: u64| (b - a) as f32 / 1000.0;
    let _ = writeln!(log, "peak scan {:.1} ms | producer {:.1} ms (largest 100 ms block {:.2} ms) | search {:.1} ms | worker setup {:.1} ms",
        ms(t0, t_peak), ms(t_peak, t_prod), block_max as f32 / 1000.0, ms(t_prod, t_search), ms(t_search, t_ready));
    let _ = writeln!(log, "candidates {} : BP {:.1} ms | OSD {} queued, {} decoded: {:.1} ms | partner {} : {:.1} ms",
        n_cand, ms(t_ready, t_cand), queued, osd_got, ms(t_cand, t_osd), partner, ms(t_osd, t_end));
    let _ = writeln!(log, "after the producer (search .. end) {:.1} ms; whole {:.1} ms; peak heap {} KB",
        ms(t_prod, t_end), ms(t0, t_end), peak / 1024);
    let miss = |(h, a): (u32, u32)| (a - h, a, 100.0 * (a - h) as f32 / a.max(1) as f32);
    let (pm, pa, pr) = miss(xip_prod);
    let (qm, qa, qr) = miss(xip_post);
    let _ = writeln!(log, "XIP cache: producer {} misses / {} accesses ({:.2} %); after the producer {} / {} ({:.2} %)", pm, pa, pr, qm, qa, qr);
    for d in &out {
        if let Some(m) = unpack77(d.message77()) {
            let _ = writeln!(log, "D {:5.1} {:4.0} {}", d.dt_sec, d.freq_hz, m.split_whitespace().collect::<Vec<_>>().join(" "));
        }
    }
    let _ = writeln!(log, "T {} decodes", out.len());
}

/// The stages after the producer on two cores: the search's carriers cut in two halves, the candidates pulled from one counter by both workers (core 0 runs the
/// partner pass first, if any), the OSD attempts of both workers ranked together and dealt out alternately.
#[allow(clippy::too_many_arguments)]
fn run_dual(
    t: &hal::Timer<hal::timer::CopyableTimer0>,
    log: &mut String,
    c1: &mut Core1,
    store: mfsk_core::ft8::decode_block::HalfDbCells,
    search: &GatedSearch,
    options: &CellsOptions,
    t0: u64,
    t_peak: u64,
    t_prod: u64,
    block_max: u64,
    base: usize,
    _xip_prod: (u32, u32),
) {
    let rate = Ft8Rate::Hz8000;
    let bins = store.carrier_bins();
    let mid = (bins.start + bins.end) / 2;
    let mut part1 = None;
    let mut job = |_: &mut [[Complex32; 8]; 79], _: &mut Ft8BpScratch| part1 = Some(search_cells(&store, search, mid..bins.end));
    c1.start(&mut job);
    let part0 = search_cells(&store, search, bins.start..mid);
    c1.wait();
    drop(job);
    let list = merge_cells_parts(&[part0, part1.unwrap()], search, rate);
    let t_search = now_us(t);
    let tables = CellTables::new();
    let qso = qso_context();
    let rounds_ctx = qso.clone().filter(|_| option_env!("PICO_QSO_ROUNDS") != Some("0"));
    let depth = options.depth();
    let n_cand = list.len().min(options.max_cand);
    let cands = &list[..n_cand];
    let next = AtomicUsize::new(0);
    let mut out1: Vec<mfsk_core::ft8::decode::DecodeResult> = Vec::new();
    let mut att1 = Vec::new();
    let mut n1 = 0usize;
    let mut cs: Box<[[Complex32; 8]; 79]> = alloc::vec![[Complex32::new(0.0, 0.0); 8]; 79].try_into().expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let t_ready = now_us(t);
    let mut job = |cs: &mut [[Complex32; 8]; 79], bp: &mut Ft8BpScratch| {
        let mut w = CellsWorker::new(cs, bp, &tables).with_options(options).with_ap_context(rounds_ctx.clone());
        w.reserve_osd_work();
        loop {
            let i = next.fetch_add(1, Ordering::Relaxed);
            if i >= cands.len() {
                break;
            }
            n1 += 1;
            if let Some(f) = w.decode_candidate_hs(&store, &cands[i].0, cands[i].1, depth, 0.25) {
                out1.push(f.res);
            }
        }
        att1 = w.take_osd_attempts();
    };
    c1.start(&mut job);
    let mut out: Vec<mfsk_core::ft8::decode::DecodeResult> = Vec::new();
    let mut w = CellsWorker::new(&mut cs, &mut bp, &tables).with_options(options);
    w.reserve_osd_work();
    let mut partner = 0;
    if qso.is_some() {
        w.set_ap_context(qso.clone());
        let mut got = Vec::new();
        partner = w.decode_partner(&store, depth, 0.25, &mut got);
        out.extend(got.into_iter().map(|f| f.res));
    }
    let t_partner = now_us(t);
    w.set_ap_context(rounds_ctx.clone());
    loop {
        let i = next.fetch_add(1, Ordering::Relaxed);
        if i >= cands.len() {
            break;
        }
        if let Some(f) = w.decode_candidate_hs(&store, &cands[i].0, cands[i].1, depth, 0.25) {
            out.push(f.res);
        }
    }
    let t_c0 = now_us(t);
    c1.wait();
    drop(job);
    let t_cand = now_us(t);
    for d in out1.drain(..) {
        if !out.iter().any(|e| e.message77() == d.message77()) {
            out.push(d);
        }
    }
    let (mut queued, mut osd_got) = (0, 0);
    if let mfsk_core::ft8::decode_block::OsdOptions::Capped { k, .. } = options.osd {
        let mut attempts = w.take_osd_attempts();
        attempts.append(&mut att1);
        queued = attempts.len();
        rank_osd_attempts(&mut attempts, k);
        let (a0, a1): (Vec<_>, Vec<_>) = attempts.iter().enumerate().partition(|(i, _)| i % 2 == 0);
        let mut job = |cs: &mut [[Complex32; 8]; 79], bp: &mut Ft8BpScratch| {
            let mut w = CellsWorker::new(cs, bp, &tables).with_options(options);
            for (_, a) in &a1 {
                if let Some(f) = w.run_osd_attempt(&store, a, depth) {
                    out1.push(f.res);
                }
            }
        };
        c1.start(&mut job);
        for (_, a) in &a0 {
            if let Some(f) = w.run_osd_attempt(&store, a, depth) {
                out.push(f.res);
                osd_got += 1;
            }
        }
        c1.wait();
        drop(job);
        osd_got += out1.len();
        out.append(&mut out1);
    }
    let t_end = now_us(t);
    let xip_post = xip_read();
    let peak = PEAK.load(Ordering::Relaxed) - base;
    let ms = |a: u64, b: u64| (b - a) as f32 / 1000.0;
    let _ = writeln!(log, "[2 cores] peak scan {:.1} ms | producer {:.1} ms (largest 100 ms block {:.2} ms) | search {:.1} ms | worker setup {:.1} ms",
        ms(t0, t_peak), ms(t_peak, t_prod), block_max as f32 / 1000.0, ms(t_prod, t_search), ms(t_search, t_ready));
    let _ = writeln!(log, "candidates {} (core 1 took {}) : partner {} on core 0 {:.1} ms, core 0 done at {:.1} ms, both {:.1} ms | OSD {} queued, {} decoded: {:.1} ms",
        n_cand, n1, partner, ms(t_ready, t_partner), ms(t_ready, t_c0), ms(t_ready, t_cand), queued, osd_got, ms(t_cand, t_end));
    let _ = writeln!(log, "after the producer (search .. end) {:.1} ms; whole {:.1} ms; peak heap {} KB; XIP after the producer {} misses / {} accesses",
        ms(t_prod, t_end), ms(t0, t_end), peak / 1024, xip_post.1 - xip_post.0, xip_post.1);
    for d in &out {
        if let Some(m) = unpack77(d.message77()) {
            let _ = writeln!(log, "D {:5.1} {:4.0} {}", d.dt_sec, d.freq_hz, m.split_whitespace().collect::<Vec<_>>().join(" "));
        }
    }
    let _ = writeln!(log, "T {} decodes", out.len());
}

// ---- method C: the band baseband (`band_bb`, `docs/notes/MIDRANGE_EMBEDDED_EVAL.md`) ---------------------------------------

static SLOT12: &[u8] = include_bytes!("../qso3_busy_12k.raw");

/// `band_bb`'s SIC on the 12 kHz slot: the baseband built block by block (100 ms = 1 200 samples, as it would arrive), then `passes` rounds of the coarse search in
/// `PICO_BANDS` bands, the candidates and the subtraction, all on the 180 KB baseband. The settings are `embedded-profile --rate 12000 --max-cand 30 --low-mem B
/// --band 1 --band-sic 3 --band-sub f32`'s.
fn run_band(t: &hal::Timer<hal::timer::CopyableTimer0>, log: &mut String) {
    use mfsk_core::__internal::ft8_band_bb::{BandFilters, BandStream, SubMode, decode_band_sic};
    let bands: usize = option_env!("PICO_BANDS").map_or(16, |s| s.parse().unwrap());
    let passes: usize = option_env!("PICO_PASSES").map_or(3, |s| s.parse().unwrap());
    let depth = mfsk_core::ft8::decode::DecodeDepth {
        llr_effort: mfsk_core::engine::frame::LlrEffort::Minimal,
        osd: true,
        jitter: false,
    };
    let base = LIVE.load(Ordering::Relaxed);
    PEAK.store(base, Ordering::Relaxed);
    let t0 = now_us(t);
    let f = BandFilters::new();
    let t_f = now_us(t);
    let mut st = BandStream::new(&f);
    let n = SLOT12.len() / 2;
    let mut blk = [0i16; 1200];
    let mut at = 0;
    let mut block_max = 0u64;
    while at < n {
        let tb = now_us(t);
        let k = 1200.min(n - at);
        for (j, b) in blk[..k].iter_mut().enumerate() {
            let i = at + j;
            *b = i16::from_le_bytes([SLOT12[2 * i], SLOT12[2 * i + 1]]);
        }
        st.feed(&blk[..k]);
        at += k;
        block_max = block_max.max(now_us(t) - tb);
    }
    let mut bb = st.finish();
    fft_stats_take(log);
    let t_bb = now_us(t);
    let mark_bb = PEAK.load(Ordering::Relaxed) - base;
    let mut now_ms = || now_us(t) as f64 / 1000.0;
    let (out, rep) = decode_band_sic(&mut bb, &f, 200.0, 3000.0, 1.3, depth, 30, bands, 1, passes, SubMode::F32, &mut now_ms);
    let t_end = now_us(t);
    let peak = PEAK.load(Ordering::Relaxed) - base;
    let ms = |a: u64, b: u64| (b - a) as f32 / 1000.0;
    let _ = writeln!(log, "[band_bb] filters {:.1} ms | baseband {:.1} ms (largest 100 ms block {:.2} ms), {} KB, peak so far {} KB",
        ms(t0, t_f), ms(t_f, t_bb), block_max as f32 / 1000.0, bb.data.len() * 4 / 1024, mark_bb / 1024);
    let _ = writeln!(log, "SIC {} passes, {} bands: {:.1} ms after the baseband, of which subtraction {:.1} ms; new per pass {:?}; peak heap {} KB",
        passes, bands, ms(t_bb, t_end), rep.subtract_ms, rep.per_pass, peak / 1024);
    for d in &out {
        if let Some(m) = unpack77(d.message77()) {
            let _ = writeln!(log, "D {:5.1} {:6.1} {}", d.dt_sec, d.freq_hz, m.split_whitespace().collect::<Vec<_>>().join(" "));
        }
    }
    fft_stats_take(log);
    let _ = writeln!(log, "T {} decodes", out.len());
}

unsafe extern "C" {
    static mut __sramfunc: u32;
    static __eramfunc: u32;
    static __siramfunc: u32;
}

#[hal::entry]
fn main() -> ! {
    // the SRAM code (`.ramfunc`, empty unless built with `PICO_RAMFUNC`): copied from its load address in flash before anything calls it
    unsafe {
        let (mut d, e, mut s) = (
            core::ptr::addr_of_mut!(__sramfunc),
            core::ptr::addr_of!(__eramfunc),
            core::ptr::addr_of!(__siramfunc),
        );
        while (d as *const u32) < e {
            core::ptr::write_volatile(d, core::ptr::read_volatile(s));
            d = d.add(1);
            s = s.add(1);
        }
    }
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    unsafe {
        let p = core::ptr::addr_of_mut!(HEAP_MEM) as *mut u8;
        ALLOC.inner.init(p as usize, HEAP_BYTES);
    }
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = hal::clocks::init_clocks_and_plls(
        XTAL_FREQ_HZ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .ok()
    .unwrap();
    let timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    let mut log = String::new();
    let last = unsafe { [0, 4, 8].map(|o| core::ptr::read_volatile((SCRATCH + o) as *const u32)) };
    if last[0] >> 16 == 0x7a11 {
        let _ = writeln!(log, "LAST RUN STOPPED: kind {} (1 panic: line, column; 2 HardFault: lr, pc) {:#x} {:#x}", last[0] & 0xffff, last[1], last[2]);
        unsafe { core::ptr::write_volatile(SCRATCH as *mut u32, 0) };
    }
    let _ = writeln!(log, "rp2350-pico: code in SRAM {} KB; sys clock {} Hz, heap arena {} KB, slot {} samples (qso3_busy, 8 kHz), QSO {:?}",
        (core::ptr::addr_of!(__eramfunc) as usize - core::ptr::addr_of!(__sramfunc) as usize) / 1024,
        clocks.system_clock.freq().to_Hz(), HEAP_BYTES / 1024, SLOT.len() / 2, option_env!("PICO_QSO"));
    let mut sio = hal::Sio::new(pac.SIO);
    let mut mc = hal::multicore::Multicore::new(&mut pac.PSM, &mut pac.PPB, &mut sio.fifo);
    mc.cores()[1].spawn(CORE1_STACK.take().unwrap(), core1_main).unwrap();
    let mut c1 = Core1 { fifo: &mut sio.fifo };
    if option_env!("PICO_FLOW") == Some("band") {
        for run in 0..2 {
            let _ = writeln!(log, "== run {} (band_bb, 1 core)", run);
            run_band(&timer, &mut log);
        }
    }
    for run in 0..(if option_env!("PICO_FLOW") == Some("band") { 0 } else { 4 }) {
        let dual = run % 2 == 1;
        let _ = writeln!(log, "== run {} ({} core{})", run, if dual { 2 } else { 1 }, if dual { "s" } else { "" });
        run_slot(&timer, &mut log, if dual { Some(&mut c1) } else { None });
    }
    let _ = writeln!(log, "DONE");

    let usb_bus = UsbBusAllocator::new(hal::usb::UsbBus::new(
        pac.USB,
        pac.USB_DPRAM,
        clocks.usb_clock,
        true,
        &mut pac.RESETS,
    ));
    let mut serial = SerialPort::new(&usb_bus);
    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x2e8a, 0x000a))
        .strings(&[StringDescriptors::default()
            .manufacturer("mfsk-core")
            .product("rp2350-pico bench")
            .serial_number("FT8")])
        .unwrap()
        .device_class(usbd_serial::USB_CLASS_CDC)
        .build();
    let bytes = log.as_bytes();
    let mut pos = bytes.len();
    loop {
        if !usb_dev.poll(&mut [&mut serial]) {
            continue;
        }
        let mut buf = [0u8; 16];
        if let Ok(n) = serial.read(&mut buf) {
            if n > 0 && buf[..n].contains(&b'B') {
                // `B`: back to the boot ROM's USB drive, for the next UF2 (no button)
                hal::reboot::reboot(
                    hal::reboot::RebootKind::BootSel {
                        picoboot_disabled: false,
                        msd_disabled: false,
                    },
                    hal::reboot::RebootArch::Normal,
                );
            }
            if n > 0 {
                pos = 0; // any other byte from the host: send the report from the start
            }
        }
        if pos < bytes.len() {
            if let Ok(n) = serial.write(&bytes[pos..(pos + 64).min(bytes.len())]) {
                pos += n;
            }
        }
    }
}

/// WATCHDOG SCRATCH0..2 (0x400d_800c..): what stopped the last run, read at the next boot (the boot ROM keeps SCRATCH4-7 for itself). 0x7a11 + kind
/// (1 panic, 2 HardFault), the line, and the PC (HardFault) or the line's column.
const SCRATCH: usize = 0x400d_800c;
fn die(kind: u32, a: u32, b: u32) -> ! {
    unsafe {
        core::ptr::write_volatile(SCRATCH as *mut u32, 0x7a11_0000 | kind);
        core::ptr::write_volatile((SCRATCH + 4) as *mut u32, a);
        core::ptr::write_volatile((SCRATCH + 8) as *mut u32, b);
    }
    // back to the boot ROM's drive: the next UF2 needs no button
    hal::reboot::reboot(
        hal::reboot::RebootKind::BootSel {
            picoboot_disabled: false,
            msd_disabled: false,
        },
        hal::reboot::RebootArch::Normal,
    );
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    let (line, col) = info.location().map_or((0, 0), |l| (l.line(), l.column()));
    die(1, line, col)
}

#[cortex_m_rt::exception]
unsafe fn HardFault(ef: &cortex_m_rt::ExceptionFrame) -> ! {
    die(2, ef.lr(), ef.pc())
}

#[unsafe(link_section = ".bi_entries")]
#[used]
pub static PICOTOOL_ENTRIES: [hal::binary_info::EntryAddr; 2] = [
    hal::binary_info::rp_program_name!(c"rp2350-pico FT8 bench"),
    hal::binary_info::rp_program_description!(c"FT8 cells window path timing"),
];
