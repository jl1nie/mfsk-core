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

#[cfg(feature = "ft8w")]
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
