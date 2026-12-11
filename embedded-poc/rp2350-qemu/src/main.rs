// SPDX-License-Identifier: GPL-3.0-only
//! The FT8 cells flow's window path (`CellsOptions::p0_window()`) on a Cortex-M33 (the RP2350's core) under QEMU's `mps2-an505`: does it build,
//! does it decode what the host decodes, how much RAM does it keep, and how many instructions does it run. The slot is embedded as 8 kHz `i16`
//! (`embedded-host`'s `embedded-slot8k`). Output goes to the semihosting console; the link fails if the image would not fit a Pico 2
//! (`memory.x`: 512 KB of RAM, 4 MB of flash).
//!
//! No `std`. The FFTs `fft-extern` asks for are the library's own software ones: the f32 planner wraps `microfft`, the i16 one wraps
//! `Plan2560Sc16` (the host port of the board's esp-dsp mixed-radix 256 x 10): **a pessimistic cost**, since a CMSIS-DSP kernel would be faster.
#![no_std]
#![no_main]

extern crate alloc;

use alloc::boxed::Box;
use alloc::string::String;
use alloc::vec::Vec;
use core::alloc::{GlobalAlloc, Layout};
use core::sync::atomic::{AtomicUsize, Ordering};

use cortex_m as _; // links `critical-section-single-core`, which `embedded-alloc` needs
use cortex_m_rt::entry;
use cortex_m_semihosting::{debug, hprintln};
use embedded_alloc::LlffHeap as Heap;
use mfsk_core::engine::dsp::fft_mixed_2560_sc16::Plan2560Sc16;
use mfsk_core::engine::fft::{Fft, Fft16, FftPlanner, FftPlanner16};
use mfsk_core::engine::source::SliceSource;
use mfsk_core::ft8::decode_block::{
    CellTables, CellsOptions, CellsProducer, CellsWorker, Ft8BpScratch, Ft8Rate, GatedSearch,
    gain_shift_for_peak, merge_cells_parts, rank_osd_attempts, search_cells,
};
use mfsk_core::engine::source::PcmSource;
use mfsk_core::ft8::decode_block::{ApContext, ApStage, SicOptions, SicStorage, sic_passes_osd, sic_signal_capacity};
use mfsk_core::msg::wsjt77::unpack77;
use num_complex::{Complex, Complex32};

/// The heap arena, in `.bss` (the linker script's RAM is the ceiling).
/// `RP2350_HEAP_KB` (build time) sets the arena; the default fits the 512 KB build with room for `.bss`, the stack and the slot's tables.
const HEAP_BYTES: usize = {
    let kb = match option_env!("RP2350_HEAP_KB") {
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

/// The allocator, counting: live bytes and the high-water mark (the peak heap is the number that decides whether it fits).
struct Counting {
    inner: Heap,
}
static LIVE: AtomicUsize = AtomicUsize::new(0);
static F32_PLANNERS: AtomicUsize = AtomicUsize::new(0);
static F32_FFTS: AtomicUsize = AtomicUsize::new(0);
static I16_PLANNERS: AtomicUsize = AtomicUsize::new(0);
static I16_FFTS: AtomicUsize = AtomicUsize::new(0);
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

// ---- the FFTs `fft-extern` asks for -------------------------------------------------------------------------------------

struct F32Fft {
    len: usize,
    inverse: bool,
}
impl Fft for F32Fft {
    fn process(&self, buf: &mut [Complex32]) {
        F32_FFTS.fetch_add(1, Ordering::Relaxed);
        // microfft: in-place, power-of-two lengths, forward only. The inverse is conj - forward - conj (scaled by nothing: rustfft's own convention).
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
            n => panic!("f32 FFT of length {n}: microfft takes powers of two"),
        }
    }
    fn len(&self) -> usize {
        self.len
    }
}
struct P32;
impl FftPlanner for P32 {
    fn plan_forward(&mut self, len: usize) -> Box<dyn Fft> {
        Box::new(F32Fft {
            len,
            inverse: false,
        })
    }
    fn plan_inverse(&mut self, len: usize) -> Box<dyn Fft> {
        Box::new(F32Fft { len, inverse: true })
    }
}
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner() -> Box<dyn FftPlanner> {
    F32_PLANNERS.fetch_add(1, Ordering::Relaxed);
    Box::new(P32)
}

struct F16_2560(Plan2560Sc16);
impl Fft16 for F16_2560 {
    fn process(&self, buf: &mut [Complex<i16>]) {
        I16_FFTS.fetch_add(1, Ordering::Relaxed);
        self.0.process(buf)
    }
    fn len(&self) -> usize {
        2560
    }
}
/// The same 2560-point transform as `Plan2560Sc16` (2560 = 256 x 10, natural order, total gain 1/256, rounded and clamped to i16), but the ten inner 256-point FFTs
/// are microfft's **f32** instead of the library's i16 kernel: the front end's FFT in single precision, on a core that has an FPU. Everything else (the
/// outer stage's twiddles and 10-point DFT, already f32 in the library) is the library's own `build_twiddles` / `fft_10`.
struct F32Plan2560 {
    tw: Box<[Complex32; 2560]>,
}
impl F32Plan2560 {
    fn new() -> Self {
        Self {
            tw: mfsk_core::engine::dsp::fft_mixed_2560_sc16::build_twiddles(),
        }
    }
}
/// Round to the nearest integer, ties away from zero (`f32::round`), saturate to `i16`: what `libm_round(x).clamp(i16::MIN as f32, i16::MAX as f32) as i16` did, with no
/// round trip through `f32`.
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
        I16_FFTS.fetch_add(1, Ordering::Relaxed);
        const N1: usize = 256;
        const N2: usize = 10;
        // the ten rows' spectra between the two stages: 20 KB of STACK for the length of the transform (not heap: the heap's peak is later in the decode, and a plan that kept
        // it would add 20 KB to that peak; measured 287 KB -> 307 KB). A firmware's stack must have room for it.
        let mut m = [Complex32::new(0.0, 0.0); 2560];
        // row n2 = the samples buf[10 * n1 + n2] as f32: the inner 256-point FFT in place, then the library's `1/256` gain and the inter-stage twiddle (the order of the
        // two multiplications is the i16 kernel's plan's)
        for n2 in 0..N2 {
            let row: &mut [Complex32; N1] = (&mut m[n2 * N1..(n2 + 1) * N1]).try_into().unwrap();
            for (c, r) in buf.chunks_exact(N2).zip(row.iter_mut()) {
                let c = c[n2];
                *r = Complex32::new(c.re as f32, c.im as f32);
            }
            let _ = microfft::complex::cfft_256(row);
            // microfft returns the spectrum in natural order; the i16 kernel's output after its bit reversal is natural order too
            for (x, w) in row.iter_mut().zip(&self.tw[n2 * N1..(n2 + 1) * N1]) {
                *x = *x * (1.0 / 256.0) * *w;
            }
        }
        // the 10-point DFT down each column, rounded and saturated to `i16`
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
        assert_eq!(len, 2560, "the FT8 cells producer at 8 kHz asks for 2560");
        if option_env!("RP2350_FRONT") != Some("i16") {
            Box::new(F32Plan2560::new())
        } else {
            Box::new(F16_2560(Plan2560Sc16::new()))
        }
    }
    fn plan_inverse(&mut self, _len: usize) -> Box<dyn Fft16> {
        panic!("no inverse i16 FFT is used by the cells flow")
    }
}
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner_16() -> Box<dyn FftPlanner16> {
    I16_PLANNERS.fetch_add(1, Ordering::Relaxed);
    Box::new(P16)
}

// ---- the run ---------------------------------------------------------------------------------------------------------------

/// The slot, 120 000 samples (15 s at 8 kHz) of i16, little endian: **loaded by QEMU into the machine's PSRAM at run time** (`-device loader,file=<slot.raw>,addr=0x80000000`),
/// where a board would have its capture: the firmware does not hold it in its own RAM (the window below is what it holds).
const SLOT_ADDR: usize = 0x8000_0000;
const SLOT_SAMPLES: usize = 120_000;
fn slot_bytes() -> &'static [u8] {
    unsafe { core::slice::from_raw_parts(SLOT_ADDR as *const u8, 2 * SLOT_SAMPLES) }
}

fn norm(s: &str) -> String {
    s.split_whitespace()
        .collect::<alloc::vec::Vec<_>>()
        .join(" ")
}

#[cfg(feature = "cmsis")]
unsafe extern "C" {
    fn arm_cfft_init_q15(s: *mut CfftInst, len: u16) -> i32;
    fn arm_cfft_q15(s: *const CfftInst, p: *mut i16, ifft: u8, bitrev: u8);
    fn arm_cfft_init_f32(s: *mut CfftInst, len: u16) -> i32;
    fn arm_cfft_f32(s: *const CfftInst, p: *mut f32, ifft: u8, bitrev: u8);
}
/// CMSIS-DSP's `arm_cfft_instance_*` (an `fftLen` and three pointers / lengths): opaque here, filled by `arm_cfft_init_*`.
#[cfg(feature = "cmsis")]
#[repr(C, align(8))]
struct CfftInst([u8; 64]);

/// `RP2350_BENCH=copy|i16|f32|q15|cf32`: 2 000 x one 256-point FFT (the inner stage of `Plan2560Sc16`, ten of them per 2560-point FFT) in the library's i16 kernel,
/// microfft's f32, CMSIS-DSP's q15 or f32 (`--features cmsis`, `RP2350_CMSIS=1`), each time on a **fresh copy of the same input** (so nothing grows or turns NaN),
/// and `copy` that refill alone: the instruction count of a kernel run is its total minus `copy`'s (the plugin counts the whole run, start-up included in both).
fn bench_kernel(which: &str, n: usize) {
    use mfsk_core::engine::dsp::fft_sc16_r2::{bit_rev_sc16, fft2r_sc16, gen_w_r2_sc16};
    let tpl_i: Vec<Complex<i16>> = (0..256)
        .map(|i| {
            Complex::new(
                ((i * 37) % 2000) as i16 - 1000,
                ((i * 91) % 2000) as i16 - 1000,
            )
        })
        .collect();
    let tpl_f: Vec<Complex32> = tpl_i
        .iter()
        .map(|c| Complex32::new(c.re as f32, c.im as f32))
        .collect();
    let mut acc = 0i32;
    match which {
        "copy" => {
            let mut a = tpl_i.clone();
            let mut b = tpl_f.clone();
            for _ in 0..n {
                a.copy_from_slice(&tpl_i);
                b.copy_from_slice(&tpl_f);
                acc += a[3].re as i32 + b[3].re as i32;
            }
        }
        "i16" => {
            let w = gen_w_r2_sc16(256);
            let mut row = tpl_i.clone();
            for _ in 0..n {
                row.copy_from_slice(&tpl_i);
                fft2r_sc16(&mut row, &w);
                bit_rev_sc16(&mut row);
                acc += row[3].re as i32;
            }
        }
        "f32" => {
            let mut row = [Complex32::new(0.0, 0.0); 256];
            for _ in 0..n {
                row.copy_from_slice(&tpl_f);
                let _ = microfft::complex::cfft_256(&mut row);
                acc += row[3].re as i32;
            }
        }
        #[cfg(feature = "cmsis")]
        "q15" => {
            let mut s = CfftInst([0; 64]);
            assert_eq!(unsafe { arm_cfft_init_q15(&mut s, 256) }, 0);
            let mut row = tpl_i.clone();
            for _ in 0..n {
                row.copy_from_slice(&tpl_i);
                unsafe { arm_cfft_q15(&s, row.as_mut_ptr() as *mut i16, 0, 1) };
                acc += row[3].re as i32;
            }
        }
        #[cfg(feature = "cmsis")]
        "cf32" => {
            let mut s = CfftInst([0; 64]);
            assert_eq!(unsafe { arm_cfft_init_f32(&mut s, 256) }, 0);
            let mut row = tpl_f.clone();
            for _ in 0..n {
                row.copy_from_slice(&tpl_f);
                unsafe { arm_cfft_f32(&s, row.as_mut_ptr() as *mut f32, 0, 1) };
                acc += row[3].re as i32;
            }
        }
        _ => {}
    }
    hprintln!("bench {} 256-pt x {}: check {}", which, n, acc);
}

/// `RP2350_MULAW=1` (the late path): the slot's audio held as G.711 mu-law, one byte a sample (120 KB at 8 kHz instead of 240 KB), expanded as the SIC
/// reads it back.
struct MuLawSource(Vec<u8>);

fn mulaw_encode(x: i16) -> u8 {
    const BIAS: i32 = 0x84;
    let mut v = x as i32;
    let sign = if v < 0 {
        v = -v;
        0x80
    } else {
        0
    };
    v = (v + BIAS).min(32_635 + BIAS);
    let mut exp = 7;
    let mut mask = 0x4000;
    while exp > 0 && v & mask == 0 {
        exp -= 1;
        mask >>= 1;
    }
    let mant = (v >> (exp + 3)) & 0x0F;
    !(sign | (exp << 4) as i32 | mant) as u8
}

fn mulaw_decode(u: u8) -> i16 {
    let u = !u;
    let sign = u & 0x80;
    let exp = ((u >> 4) & 0x07) as i32;
    let mant = (u & 0x0F) as i32;
    let v = (((mant << 3) + 0x84) << exp) - 0x84;
    (if sign != 0 { -v } else { v }) as i16
}

impl PcmSource for MuLawSource {
    fn len(&self) -> usize {
        self.0.len()
    }
    fn read(&mut self, start: i64, out: &mut [i16]) {
        for (j, o) in out.iter_mut().enumerate() {
            let i = start + j as i64;
            *o = if i >= 0 && (i as usize) < self.0.len() {
                mulaw_decode(self.0[i as usize])
            } else {
                0
            };
        }
    }
}

/// `RP2350_QSO="MYCALL CALL stage freq_hz dt_sec"` (stage `replying` / `rogers` / `signoff`): the operator's QSO, set on the worker for the rounds, and the
/// partner pass (`CellsWorker::decode_partner`) run once after the slot's decodes.
fn qso_context() -> Option<ApContext> {
    let s = option_env!("RP2350_QSO")?;
    let f: Vec<&str> = s.split_whitespace().collect();
    let stage: ApStage = f[2].parse().expect("the QSO stage is calling, replying, rogers or signoff");
    ApContext::new(f[0], f[1], stage, f[3].parse().unwrap(), f[4].parse().unwrap())
}

/// The board's web UI core (`mfsk-app-shared/src/web_ui.rs`: pure `core`), the one source file the firmware would ship.
#[allow(dead_code)]
#[path = "../../mfsk-app-shared/src/web_ui.rs"]
mod web_ui;

/// `RP2350_WEB=<n>`: n rounds of what a Pico's HTTP task does per connection, with the ring full of the longest messages: `parse` a request, then write the
/// answer through a writer that keeps nothing (a socket's chunked writer would; its own frames are not in this number). Prints the stack the calls used
/// (the area below the caller painted before and scanned after), the heap's live and peak bytes before and after (the layer allocates nothing: it must say 0),
/// and the largest answer. The instructions are the plugin's whole-run `INSNS`: run n = 1 and n = 201 and take the difference (`run.sh`'s way).
fn web_bench(n: usize) {
    use core::fmt::Write;
    use web_ui::*;
    struct Count(usize);
    impl Write for Count {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            self.0 += s.len();
            Ok(())
        }
    }
    let mut ring = Ring::new();
    for i in 0..ROWS {
        ring.push(Row::new(86_399, -24, -250, 4_999, i % 2 == 0, "W8ABC/P <...> RR73 +12 PM95 ABCDEFGH XYZ"));
    }
    let status = Status { utc_s: 86_399, dial_hz: 14_074_000, source: "icom", proto: "ft8", slots: 99_999, dropped: 99, heap_kb: 380, armed: true, qso: QsoStatus::OFF };
    let reqs: [&[u8]; 4] = [
        b"GET /state.json HTTP/1.1\r\nHost: 192.168.1.50\r\nAccept: */*\r\nUser-Agent: Mozilla/5.0\r\n\r\n",
        b"GET / HTTP/1.1\r\nHost: 192.168.1.50\r\n\r\n",
        b"POST /cmd HTTP/1.1\r\nHost: 192.168.1.50\r\nContent-Length: 20\r\n\r\ndial 14074000 usb-d\r\n",
        b"GET /nope HTTP/1.1\r\n\r\n",
    ];
    let live0 = LIVE.load(Ordering::Relaxed);
    let peak0 = PEAK.load(Ordering::Relaxed);
    // paint the stack below this frame, run, scan: the depth the calls reached
    const PAINT: u32 = 0xA55A_A55A;
    let sp = cortex_m::register::msp::read() as usize;
    let (lo, hi) = (sp - 8192, sp - 64);
    let mut a = lo;
    while a < hi {
        unsafe { core::ptr::write_volatile(a as *mut u32, PAINT) };
        a += 4;
    }
    let mut sink = 0usize;
    let mut biggest = 0usize;
    for i in 0..n {
        let r = reqs[i % reqs.len()];
        let mut c = Count(0);
        match parse(core::hint::black_box(r)) {
            Request::State => {
                let _ = write_head(&mut c, 200, "application/json", None);
                let _ = render_state(&mut c, &status, &ring);
            }
            Request::Index => {
                let _ = write_head(&mut c, 200, "text/html", Some(INDEX_HTML.len()));
                c.0 += INDEX_HTML.len();
            }
            Request::Command(l) => {
                sink += is_keying(l) as usize;
                let _ = write_head(&mut c, 200, "text/plain", Some(3));
            }
            _ => {
                let _ = write_head(&mut c, 404, "text/plain", Some(0));
            }
        }
        biggest = biggest.max(c.0);
        sink += c.0;
    }
    let mut m = lo;
    while m < hi && unsafe { core::ptr::read_volatile(m as *const u32) } == PAINT {
        m += 4;
    }
    let depth = sp - m;
    core::hint::black_box(sink);
    hprintln!(
        "WEB rounds {}, largest answer {} B, stack used by the calls {} B (area {} B), heap live {} -> {} B, peak {} -> {} B, ring {} B, row {} B",
        n,
        biggest,
        depth,
        hi - lo,
        live0,
        LIVE.load(Ordering::Relaxed),
        peak0,
        PEAK.load(Ordering::Relaxed),
        core::mem::size_of::<Ring>(),
        core::mem::size_of::<Row>()
    );
}

#[entry]
fn main() -> ! {
    unsafe {
        let p = core::ptr::addr_of_mut!(HEAP_MEM) as *mut u8;
        ALLOC.inner.init(p as usize, HEAP_BYTES);
    }
    if let Some(n) = option_env!("RP2350_WEB") {
        web_bench(n.parse().unwrap());
        debug::exit(debug::EXIT_SUCCESS);
        loop {}
    }
    if let Some(w) = option_env!("RP2350_BENCH") {
        bench_kernel(w, 2000);
        debug::exit(debug::EXIT_SUCCESS);
        loop {}
    }
    // The slot arrives in 800-sample blocks (a CoreS3 chunk, 100 ms at 8 kHz) from flash, as from a capture; only a sliding window of it is held in RAM
    // (`CellsProducer::advance_window`): the slot's 240 KB would not fit a Pico 2 beside the cells. `RP2350_WHOLE_SLOT=1` keeps the whole slot in the heap, as the first
    // version did (the 514 KB figure).
    let slot = |i: usize| i16::from_le_bytes([slot_bytes()[2 * i], slot_bytes()[2 * i + 1]]);
    let n_samples = SLOT_SAMPLES;
    let peak_abs = (0..n_samples)
        .map(|i| (slot(i) as i32).abs())
        .max()
        .unwrap_or(0);
    // The board's window path (`m5stack-cores3-app/src/cells_pipeline.rs`), not `decode_block_cells_with`: that one builds the whole band in one call for the host.
    // Here: ONE store of half-dB cells (172 224 B) made by a `CellsProducer` from the audio, the search over it, then `CellsWorker` decodes each candidate from it.
    let which = option_env!("RP2350_PRESET").unwrap_or("window");
    let options = if which == "late" {
        // `RP2350_PASSES=n`: the SIC's passes in all (p1_late's 2 otherwise)
        match option_env!("RP2350_PASSES") {
            Some(p) => CellsOptions::p1_late().with_sic(Some(SicOptions::new(p.parse().unwrap()))),
            None => CellsOptions::p1_late(),
        }
    } else {
        CellsOptions::p0_window()
    };
    // the late path subtracts decoded signals from the AUDIO and makes the cells of the residual: the slot's audio is held (in the heap, counted)
    let late = which == "late";
    let whole = option_env!("RP2350_WHOLE_SLOT").is_some() || late;
    let base = LIVE.load(Ordering::Relaxed);
    PEAK.store(base, Ordering::Relaxed);
    hprintln!(
        "slot: {} samples at 8 kHz, {}; heap arena {} KB",
        n_samples,
        if whole {
            "whole slot held"
        } else {
            "sliding window held"
        },
        HEAP_BYTES / 1024
    );

    let search = GatedSearch::new(200.0, 3000.0, 1.3, 30usize.max(options.max_cand));
    let rate = Ft8Rate::Hz8000;
    let mut producer = CellsProducer::new(rate, &search, gain_shift_for_peak(peak_abs))
        .expect("the cells producer runs at 8 kHz");
    let stage = option_env!("RP2350_STAGE").unwrap_or("all");
    let mut window_most = 0usize;
    let mut audio: Vec<i16> = Vec::new();
    if whole {
        audio = (0..n_samples).map(slot).collect();
        if stage != "feed" {
            producer.finish_window(&audio, 0);
        }
        window_most = audio.len();
    } else {
        let block: usize = option_env!("RP2350_BLOCK").map_or(800, |s| s.parse().unwrap());
        let mut win: Vec<i16> = Vec::with_capacity(3_200 + 2_560 + 800);
        let (mut first, mut arrived) = (0usize, 0usize);
        while arrived < n_samples {
            let n = block.min(n_samples - arrived);
            win.extend((arrived..arrived + n).map(slot));
            arrived += n;
            if stage != "feed" {
                producer.advance_window(&win, first);
            }
            // drop the dead head only when it is 2 560 samples (two pairs' step): a `drain` moves the whole tail, and on a core without a fast memmove that is the cost
            let keep = if stage == "feed" {
                arrived
                    .min(first + win.len())
                    .saturating_sub(3_200)
                    .max(first)
            } else {
                producer.first_needed().clamp(first, arrived)
            };
            if keep - first >= 2_560 {
                win.drain(..keep - first);
                first = keep;
            }
            window_most = window_most.max(win.len());
        }
        if stage != "feed" {
            producer.finish_window(&win, first);
        }
    }
    if stage == "feed" || stage == "producer" {
        hprintln!(
            "stage {} done: {} rows",
            stage,
            producer.store().filled_rows()
        );
        debug::exit(debug::EXIT_SUCCESS);
        loop {}
    }
    hprintln!(
        "audio held at most: {} samples ({} KB)",
        window_most,
        window_most * 2 / 1024
    );
    let mark_producer = PEAK.load(Ordering::Relaxed) - base;
    // the producer's transform and frame buffers, and the window path's audio, are not read again: freed before the search (`into_store`)
    let mut store = producer.into_store();
    if !late {
        audio = Vec::new();
    }
    let part = search_cells(&store, &search, store.carrier_bins());
    let list = merge_cells_parts(core::slice::from_ref(&part), &search, rate);
    let mark_search = PEAK.load(Ordering::Relaxed) - base;
    let tables = CellTables::new();
    let mut cs: Box<[[Complex32; 8]; 79]> = alloc::vec![[Complex32::new(0.0, 0.0); 8]; 79]
        .try_into()
        .expect("79 x 8");
    let mut bp = Box::new(Ft8BpScratch::new());
    let qso = qso_context();
    // `RP2350_QSO_ROUNDS=0`: the context only for the partner pass, not for the rounds
    let in_rounds = option_env!("RP2350_QSO_ROUNDS") != Some("0");
    let mut worker = CellsWorker::new(&mut cs, &mut bp, &tables)
        .with_options(&options)
        .with_ap_context(qso.filter(|_| in_rounds));
    worker.reserve_osd_work();
    let mark_worker = PEAK.load(Ordering::Relaxed) - base;
    let depth = options.depth();
    let mut out: Vec<mfsk_core::ft8::decode::DecodeResult> = Vec::new();
    if late {
        // the board's late path (`m5stack-cores3-app/src/cells_sic.rs`): `ft8dec`'s incremental subtraction over the caller's memory, the cells of the store rewritten by every later pass
        let passes = options.sic.map_or(1, |s| s.passes);
        let osd_k = match options.osd {
            mfsk_core::ft8::decode_block::OsdOptions::Capped { k, .. } => k,
            _ => 0,
        };
        let mut storage = SicStorage::new(rate, sic_signal_capacity(options.max_cand, passes));
        let mark_storage = PEAK.load(Ordering::Relaxed) - base;
        // `RP2350_MULAW=1`: the slot's audio held as mu-law (120 KB) instead of i16 (240 KB)
        let mut mulaw = option_env!("RP2350_MULAW").map(|_| {
            let m = MuLawSource(audio.iter().map(|&x| mulaw_encode(x)).collect());
            audio = Vec::new();
            m
        });
        // `sic_passes_osd` takes its source by type: one call for each
        macro_rules! sic {
            ($src:expr) => {
                sic_passes_osd(
                    $src,
                    rate,
                    &search,
                    options.max_cand,
                    depth,
                    passes,
                    &list,
                    &mut store,
                    &tables,
                    &mut worker,
                    &mut storage.scratch(),
                    osd_k,
                )
            };
        }
        out = match mulaw.as_mut() {
            Some(m) => sic!(m),
            None => sic!(&mut SliceSource(&audio)),
        };
        hprintln!(
            "late path: {} passes, OSD cap {}, SicStorage ready at {} KB, {} decodes",
            passes,
            osd_k,
            mark_storage / 1024,
            out.len()
        );
    }
    for (c, hs) in list
        .into_iter()
        .take(if late { 0 } else { options.max_cand })
    {
        if let Some(f) = worker.decode_candidate_hs(&store, &c, hs, depth, 0.25) {
            out.push(f.res);
        }
    }
    // The deferred OSD pass (the board's `Job::Osd`): the candidates whose BP staircase failed were queued by the worker; the best `k` of them are run for the OSD alone.
    if let (false, mfsk_core::ft8::decode_block::OsdOptions::Capped { k, .. }) = (late, options.osd)
    {
        let mut attempts = worker.take_osd_attempts();
        let queued = attempts.len();
        rank_osd_attempts(&mut attempts, k);
        let mut got = 0;
        for a in &attempts {
            if let Some(f) = worker.run_osd_attempt(&store, a, depth) {
                out.push(f.res);
                got += 1;
            }
        }
        hprintln!(
            "OSD pass: {} queued, the best {} run, {} decoded",
            queued,
            attempts.len(),
            got
        );
    }
    if qso.is_some() {
        worker.set_ap_context(qso);
        let mut got = Vec::new();
        let added = worker.decode_partner(&store, depth, 0.25, &mut got);
        hprintln!("partner pass: {} decoded", added);
        for f in got {
            if !out.iter().any(|d| d.message77() == f.res.message77()) {
                out.push(f.res);
            }
        }
    }
    hprintln!(
        "peak heap after the producer {} KB, after the search {} KB, with the worker ready {} KB",
        mark_producer / 1024,
        mark_search / 1024,
        mark_worker / 1024
    );
    let peak = PEAK.load(Ordering::Relaxed) - base;
    for d in &out {
        if let Some(m) = unpack77(d.message77()) {
            hprintln!("D {}", norm(&m));
        }
    }
    hprintln!(
        "FFT: f32 planner asked {} times, {} f32 FFTs run; i16 planner asked {} times, {} i16 (2560-point) FFTs run",
        F32_PLANNERS.load(Ordering::Relaxed),
        F32_FFTS.load(Ordering::Relaxed),
        I16_PLANNERS.load(Ordering::Relaxed),
        I16_FFTS.load(Ordering::Relaxed)
    );
    hprintln!(
        "T {} decodes, peak heap {} bytes ({} KB), preset {}",
        out.len(),
        peak,
        peak / 1024,
        which
    );
    debug::exit(debug::EXIT_SUCCESS);
    loop {}
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    hprintln!("PANIC: {}", info);
    debug::exit(debug::EXIT_FAILURE);
    loop {}
}
