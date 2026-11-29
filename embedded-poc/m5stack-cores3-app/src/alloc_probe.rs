//! A global-allocator wrapper that counts, **per task and per size class, the net bytes the Rust code holds in internal DRAM** (`alloc-probe` feature, off in every shipped build).
//!
//! Why: after the first slot the late path and the window path each keep tens of kB of internal DRAM that nothing explains (`FT8_WINDOW_AND_COARSE_DESIGN.md` section 36: free internal 49.6 -> 25.6 kB
//! over the late task's first job). A change in `free_internal` cannot say whose it is (the display, WiFi and the storage task allocate in between). This says whose, and in what sizes.
//!
//! It must not perturb what it measures (`feedback_diagnostic_probe_must_not_perturb`): **it allocates nothing** (a fixed table of atomics), takes no lock, and logs only from [`dump`], called where the
//! `[mem]` lines already are. An allocation counts for the task that made it and a free for the task that made it, which is the same task for every `Vec` / `Box` that stays where it was made; a block
//! made in one task and dropped in another leaves the first with a plus and the second with a minus (the table's sum stays right). C allocations (WiFi, lwIP, the USB stack) are not seen: the gap to
//! `free_internal` is theirs. "Internal" is the address range of the S3's internal DRAM.

use core::alloc::{GlobalAlloc, Layout};
use core::sync::atomic::{AtomicI32, AtomicUsize, Ordering};
use std::alloc::System;

/// Internal DRAM on the ESP32-S3 (`SOC_DRAM_LOW`..`SOC_DRAM_HIGH`, with the cache-mapped part below it).
const INTERNAL_LO: usize = 0x3FC8_0000;
const INTERNAL_HI: usize = 0x3FD0_0000;
const TASKS: usize = 32;
/// Size classes: up to 64 B, 256 B, 1 KiB, 2 KiB (the `SPIRAM_MALLOC_ALWAYSINTERNAL` limit), above.
const CLASSES: usize = 5;

static HANDLES: [AtomicUsize; TASKS] = [const { AtomicUsize::new(0) }; TASKS];
static NET: [[AtomicI32; CLASSES]; TASKS] = [const { [const { AtomicI32::new(0) }; CLASSES] }; TASKS];

fn class(size: usize) -> usize {
    match size {
        0..=64 => 0,
        65..=256 => 1,
        257..=1024 => 2,
        1025..=2048 => 3,
        _ => 4,
    }
}

/// The table slot of the calling task (claimed on first use; the last slot takes the overflow).
fn slot() -> usize {
    // SAFETY: no arguments.
    let h = unsafe { esp_idf_svc::sys::xTaskGetCurrentTaskHandle() } as usize;
    for i in 0..TASKS {
        let cur = HANDLES[i].load(Ordering::Relaxed);
        if cur == h {
            return i;
        }
        if cur == 0 && HANDLES[i].compare_exchange(0, h, Ordering::AcqRel, Ordering::Acquire).map_or_else(|v| v == h, |_| true) {
            return i;
        }
    }
    TASKS - 1
}

fn add(p: *mut u8, size: usize, sign: i32) {
    let a = p as usize;
    if (INTERNAL_LO..INTERNAL_HI).contains(&a) {
        NET[slot()][class(size)].fetch_add(sign * size as i32, Ordering::Relaxed);
    }
}

pub struct Probe;

unsafe impl GlobalAlloc for Probe {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(l) };
        if !p.is_null() {
            add(p, l.size(), 1);
        }
        p
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        let p = unsafe { System.alloc_zeroed(l) };
        if !p.is_null() {
            add(p, l.size(), 1);
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        add(p, l.size(), -1);
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, new: usize) -> *mut u8 {
        let q = unsafe { System.realloc(p, l, new) };
        if !q.is_null() {
            add(p, l.size(), -1);
            add(q, new, 1);
        }
        q
    }
}

/// Log the table: per task that holds anything, its net internal bytes by size class (<=64 / <=256 / <=1K / <=2K / larger) and the total, then the sum over tasks.
pub fn dump(label: &str) {
    let mut sum = 0i32;
    for i in 0..TASKS {
        let h = HANDLES[i].load(Ordering::Relaxed);
        if h == 0 {
            continue;
        }
        let c: [i32; CLASSES] = core::array::from_fn(|k| NET[i][k].load(Ordering::Relaxed));
        let total: i32 = c.iter().sum();
        if total.abs() < 256 {
            continue;
        }
        sum += total;
        // SAFETY: a handle this table recorded; a deleted task's name is read from freed memory at worst, in a probe.
        let name = unsafe {
            let p = esp_idf_svc::sys::pcTaskGetName(h as _);
            if p.is_null() { "?" } else { core::ffi::CStr::from_ptr(p).to_str().unwrap_or("?") }
        };
        log::info!("[alloc-probe] {label}: {name:<12} {total:>7} B  (<=64 {:>6} | <=256 {:>6} | <=1K {:>6} | <=2K {:>6} | larger {:>6})", c[0], c[1], c[2], c[3], c[4]);
    }
    log::info!("[alloc-probe] {label}: Rust internal total {sum} B");
}
