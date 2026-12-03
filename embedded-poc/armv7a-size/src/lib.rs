// SPDX-License-Identifier: GPL-3.0-only
//! The size probe: one `probe` entry per feature, linked at 0 with `--gc-sections` by `run.sh`. The FFT planner is a stub (the
//! host brings its own, CMSIS-DSP or the like), so it is not counted, unless `fft` links mfsk-core's own
//! (`BuiltinPlanner` / `BuiltinPlanner16`); the allocator and the panic go to the host (`host.s`).
#![no_std]
extern crate alloc;
use alloc::boxed::Box;
#[cfg_attr(feature = "fft", allow(unused_imports))]
use mfsk_core::engine::fft::{Fft, Fft16, FftPlanner, FftPlanner16};
#[cfg_attr(feature = "fft", allow(unused_imports))]
use num_complex::{Complex, Complex32};

#[cfg(not(feature = "fft"))]
struct N(usize);
#[cfg(not(feature = "fft"))]
impl Fft for N {
    fn process(&self, _: &mut [Complex32]) {}
    fn len(&self) -> usize {
        self.0
    }
}
#[cfg(not(feature = "fft"))]
impl Fft16 for N {
    fn process(&self, _: &mut [Complex<i16>]) {}
    fn len(&self) -> usize {
        self.0
    }
}
#[cfg(not(feature = "fft"))]
struct P;
#[cfg(not(feature = "fft"))]
impl FftPlanner for P {
    fn plan_forward(&mut self, n: usize) -> Box<dyn Fft> {
        Box::new(N(n))
    }
    fn plan_inverse(&mut self, n: usize) -> Box<dyn Fft> {
        Box::new(N(n))
    }
}
#[cfg(not(feature = "fft"))]
impl FftPlanner16 for P {
    fn plan_forward(&mut self, n: usize) -> Box<dyn Fft16> {
        Box::new(N(n))
    }
    fn plan_inverse(&mut self, n: usize) -> Box<dyn Fft16> {
        Box::new(N(n))
    }
}
#[cfg(not(feature = "fft"))]
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner() -> Box<dyn FftPlanner> {
    Box::new(P)
}
#[cfg(not(feature = "fft"))]
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner_16() -> Box<dyn FftPlanner16> {
    Box::new(P)
}
#[cfg(feature = "fft-all")]
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner_16() -> Box<dyn FftPlanner16> {
    Box::new(mfsk_core::engine::fft::BuiltinPlanner16)
}
#[cfg(feature = "fft")]
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner() -> Box<dyn FftPlanner> {
    Box::new(mfsk_core::engine::fft::BuiltinPlanner)
}
#[cfg(all(feature = "fft", not(feature = "fft-all")))]
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_make_default_fft_planner_16() -> Box<dyn FftPlanner16> {
    // The one row transform the flow plans, as an app that runs one flow would (`BuiltinPlanner16` holds all four: ~6 KB more).
    struct One;
    impl FftPlanner16 for One {
        fn plan_forward(&mut self, _: usize) -> Box<dyn Fft16> {
            #[cfg(feature = "ft4c8")]
            return Box::new(mfsk_core::engine::dsp::fft_mixed_768_sc16::Plan768Sc16::new());
            /// The FT8 window path alone, driven as `rp2350-qemu` drives it (producer, search, worker, the deferred OSD pass): no subtraction.
/// `ft8w` goes through `decode_block_cells_with`, whose options are a run-time value, so it also links the subtraction passes.
#[cfg(any(feature = "ft8win", feature = "ft8n"))]
#[unsafe(no_mangle)]
pub extern "C" fn probe(pcm: *const i16, n: usize) -> usize {
    use mfsk_core::ft8::decode_block::{
        CellTables, CellsOptions, CellsProducer, CellsWorker, Ft8BpScratch, Ft8Rate, GatedSearch,
        OsdOptions, gain_shift_for_peak, merge_cells_parts, search_cells,
    };
    let a = unsafe { core::slice::from_raw_parts(pcm, n) };
    #[allow(unused_mut)]
    let mut o = CellsOptions::p0_window();
    #[cfg(feature = "ft8n")]
    {
        o.osd = OsdOptions::Off;
    }
    let s = GatedSearch::new(200.0, 3000.0, 1.3, o.max_cand);
    let rate = Ft8Rate::Hz8000;
    let peak = a.iter().map(|x| x.unsigned_abs()).max().unwrap_or(0);
    let Some(mut p) = CellsProducer::new(rate, &s, gain_shift_for_peak(i32::from(peak))) else {
        return 0;
    };
    p.finish_window(a, 0);
    let store = p.into_store();
    let part = search_cells(&store, &s, store.carrier_bins());
    let list = merge_cells_parts(core::slice::from_ref(&part), &s, rate);
    let tables = CellTables::new();
    let mut cs: Box<[[Complex32; 8]; 79]> =
        alloc::vec![[Complex32::new(0.0, 0.0); 8]; 79].try_into().unwrap_or_else(|_| unsafe { host_halt() });
    let mut bp = Box::new(Ft8BpScratch::new());
    let mut w = CellsWorker::new(&mut cs, &mut bp, &tables).with_options(&o);
    let depth = o.depth();
    let mut out = alloc::vec::Vec::new();
    for (c, hs) in list.into_iter().take(o.max_cand) {
        if let Some(f) = w.decode_candidate_hs(&store, &c, hs, depth, 0.25) {
            out.push(f.res);
        }
    }
    #[cfg(feature = "ft8win")]
    if let OsdOptions::Capped { k, .. } = o.osd {
        let mut at = w.take_osd_attempts();
        mfsk_core::ft8::decode_block::rank_osd_attempts(&mut at, k);
        for x in &at {
            if let Some(f) = w.run_osd_attempt(&store, x, depth) {
                out.push(f.res);
            }
        }
    }
    count(&out)
}

#[cfg(all(feature = "ft4c", not(feature = "ft4c8")))]
            return Box::new(mfsk_core::engine::dsp::fft_mixed_1152_sc16::Plan1152Sc16::new());
            #[cfg(not(feature = "ft4c"))]
            return Box::new(mfsk_core::engine::dsp::fft_mixed_2560_sc16::Plan2560Sc16::new());
        }
        fn plan_inverse(&mut self, _: usize) -> Box<dyn Fft16> {
            unsafe { host_halt() }
        }
    }
    Box::new(One)
}

/// What a decode hands the caller: its text (`text`) or its 77 bits.
fn count(r: &[mfsk_core::engine::frame::DecodeResult]) -> usize {
    #[cfg(feature = "text")]
    {
        r.iter()
            .filter(|d| mfsk_core::msg::wsjt77::unpack77(d.message77()).is_some())
            .count()
    }
    #[cfg(not(feature = "text"))]
    {
        r.iter().map(|d| d.message77()[0] as usize).sum()
    }
}

#[cfg(all(feature = "ft8w", not(feature = "ft8win")))]
#[unsafe(no_mangle)]
pub extern "C" fn probe(pcm: *const i16, n: usize) -> usize {
    use mfsk_core::ft8::decode_block::{
        CellsOptions, Ft8Rate, GatedSearch, decode_block_cells_with,
    };
    let a = unsafe { core::slice::from_raw_parts(pcm, n) };
    let o = CellsOptions::p0_window();
    let s = GatedSearch::new(200.0, 3000.0, 1.3, o.max_cand);
    count(&decode_block_cells_with(a, Ft8Rate::Hz8000, &s, &o).unwrap_or_default())
}

#[cfg(all(feature = "ft4c", not(feature = "ft4c8")))]
#[unsafe(no_mangle)]
pub extern "C" fn probe(pcm: *const i16, n: usize) -> usize {
    let a = unsafe { core::slice::from_raw_parts(pcm, n) };
    count(&mfsk_core::ft4::cells::decode_slot(
        a,
        &mfsk_core::ft4::cells::Ft4CellsOptions::p0(),
    ))
}

#[cfg(feature = "ft4c8")]
#[unsafe(no_mangle)]
pub extern "C" fn probe(pcm: *const i16, n: usize) -> usize {
    use mfsk_core::ft4::cells::{Ft4CellsOptions, Ft4Rate, decode_slot_at};
    let a = unsafe { core::slice::from_raw_parts(pcm, n) };
    count(&decode_slot_at(
        a,
        Ft4Rate::Hz8000,
        &Ft4CellsOptions::p0_for(Ft4Rate::Hz8000),
    ))
}

unsafe extern "C" {
    fn host_alloc(size: usize, align: usize) -> *mut u8;
    fn host_free(p: *mut u8);
    fn host_halt() -> !;
}
struct A;
unsafe impl core::alloc::GlobalAlloc for A {
    unsafe fn alloc(&self, l: core::alloc::Layout) -> *mut u8 {
        unsafe { host_alloc(l.size(), l.align()) }
    }
    unsafe fn dealloc(&self, p: *mut u8, _: core::alloc::Layout) {
        unsafe { host_free(p) }
    }
}
#[global_allocator]
static G: A = A;
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    unsafe { host_halt() }
}
