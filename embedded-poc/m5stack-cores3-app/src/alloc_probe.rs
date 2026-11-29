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
use core::sync::atomic::{AtomicU32, AtomicI32, AtomicUsize, Ordering};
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

/// Live internal allocations of 256 B or more: (address, size, task slot). Lets a task's holdings be listed by exact size and matched to a type's `size_of`.
const LIVE: usize = 1024;
static LIVE_PTR: [AtomicUsize; LIVE] = [const { AtomicUsize::new(0) }; LIVE];
static LIVE_SZ: [AtomicUsize; LIVE] = [const { AtomicUsize::new(0) }; LIVE];
static PHASE: AtomicUsize = AtomicUsize::new(0);
static LIVE_PHASE: [AtomicUsize; LIVE] = [const { AtomicUsize::new(0) }; LIVE];
static LIVE_TASK: [AtomicUsize; LIVE] = [const { AtomicUsize::new(0) }; LIVE];

fn live_add(a: usize, size: usize, task: usize) {
    for i in 0..LIVE {
        if LIVE_PTR[i].compare_exchange(0, a, Ordering::AcqRel, Ordering::Relaxed).is_ok() {
            LIVE_SZ[i].store(size, Ordering::Relaxed);
            LIVE_TASK[i].store(task, Ordering::Relaxed);
            LIVE_PHASE[i].store(PHASE.load(Ordering::Relaxed), Ordering::Relaxed);
            return;
        }
    }
}

fn live_remove(a: usize) {
    for i in 0..LIVE {
        if LIVE_PTR[i].load(Ordering::Relaxed) == a {
            let _ = LIVE_PTR[i].compare_exchange(a, 0, Ordering::AcqRel, Ordering::Relaxed);
            return;
        }
    }
}

/// The task whose small blocks (32 B and up) are listed too: the FT4 cells flow's core-1 worker (a leak of under 256 B a slot,
/// 2026-11-29). By name, read without allocating.
fn is_watched_task() -> bool {
    // SAFETY: the current task's name, a NUL-terminated C string the kernel owns
    let p = unsafe { esp_idf_svc::sys::pcTaskGetName(core::ptr::null_mut()) };
    if p.is_null() {
        return false;
    }
    let name = unsafe { core::ffi::CStr::from_ptr(p) };
    matches!(name.to_bytes(), b"ft4_cells1" | b"ft4_slot")
}

/// Where the watched tasks' 91-byte blocks were made (the size of a decode's information bits, the blocks a leaking run kept,
/// 2026-11-29): the block's address, the milestone, and the first PCs of the allocation's backtrace.
const BT_N: usize = 128;
const BT_DEPTH: usize = 12;
static BT_ADDR: [AtomicUsize; BT_N] = [const { AtomicUsize::new(0) }; BT_N];
static BT_PHASE: [AtomicUsize; BT_N] = [const { AtomicUsize::new(0) }; BT_N];
static BT_PC: [[AtomicU32; BT_DEPTH]; BT_N] = [const { [const { AtomicU32::new(0) }; BT_DEPTH] }; BT_N];

fn bt_record(a: usize) {
    let Some(i) = (0..BT_N).find(|&i| BT_ADDR[i].compare_exchange(0, a, Ordering::AcqRel, Ordering::Relaxed).is_ok()) else {
        return;
    };
    BT_PHASE[i].store(PHASE.load(Ordering::Relaxed), Ordering::Relaxed);
    let mut f = esp_idf_svc::sys::esp_backtrace_frame_t::default();
    // SAFETY: the IDF's own backtrace walk over this task's stack, started here (it spills the register windows first)
    unsafe { esp_idf_svc::sys::esp_backtrace_get_start(&mut f.pc, &mut f.sp, &mut f.next_pc) };
    for d in 0..BT_DEPTH {
        // a windowed return address carries the window size in its top two bits
        BT_PC[i][d].store((f.pc & 0x3fff_ffff) | 0x4000_0000, Ordering::Relaxed);
        if f.next_pc == 0 || !unsafe { esp_idf_svc::sys::esp_backtrace_get_next_frame(&mut f) } {
            break;
        }
    }
}

fn bt_remove(a: usize) {
    for i in 0..BT_N {
        if BT_ADDR[i].load(Ordering::Relaxed) == a {
            for d in 0..BT_DEPTH {
                BT_PC[i][d].store(0, Ordering::Relaxed);
            }
            let _ = BT_ADDR[i].compare_exchange(a, 0, Ordering::AcqRel, Ordering::Relaxed);
            return;
        }
    }
}

fn add(p: *mut u8, size: usize, sign: i32) {
    let a = p as usize;
    if (INTERNAL_LO..INTERNAL_HI).contains(&a) {
        let t = slot();
        NET[t][class(size)].fetch_add(sign * size as i32, Ordering::Relaxed);
        if sign > 0 {
            if size >= 256 || (size >= 32 && is_watched_task()) {
                live_add(a, size, t);
                if size == 91 && is_watched_task() {
                    bt_record(a);
                }
            }
        } else if size >= 32 {
            if size == 91 {
                bt_remove(a);
            }
            // whichever task frees it: a watched block is often freed by another (the worker's results, by the slot task)
            live_remove(a);
        }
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
    let ph = PHASE.fetch_add(1, Ordering::Relaxed);
    log::info!("[alloc-probe] milestone {ph} = {label}");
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
    // the live blocks of 256 B or more, by task: "size x count" (sizes are the requested bytes)
    for t in 0..TASKS {
        let h = HANDLES[t].load(Ordering::Relaxed);
        if h == 0 {
            continue;
        }
        let mut sizes: [usize; 48] = [0; 48];
        let mut phases: [usize; 48] = [0; 48];
        let mut n = 0;
        for i in 0..LIVE {
            if LIVE_PTR[i].load(Ordering::Relaxed) != 0 && LIVE_TASK[i].load(Ordering::Relaxed) == t && n < 48 {
                sizes[n] = LIVE_SZ[i].load(Ordering::Relaxed);
                phases[n] = LIVE_PHASE[i].load(Ordering::Relaxed);
                n += 1;
            }
        }
        if n == 0 {
            continue;
        }
        // keep each size with its phase: sort the pairs by size
        let mut pairs: [(usize, usize); 48] = [(0, 0); 48];
        for k in 0..n {
            pairs[k] = (sizes[k], phases[k]);
        }
        pairs[..n].sort_unstable();
        let name = unsafe {
            let p = esp_idf_svc::sys::pcTaskGetName(h as _);
            if p.is_null() { "?" } else { core::ffi::CStr::from_ptr(p).to_str().unwrap_or("?") }
        };
        let total: usize = pairs[..n].iter().map(|x| x.0).sum();
        let mut line = std::string::String::new();
        for chunk in pairs[..n].chunks(12) {
            line.clear();
            for (v, ph) in chunk {
                use core::fmt::Write;
                let _ = write!(line, "{v}@{ph} ");
            }
            log::info!("[alloc-probe] {label}: live>=256 {name:<10} ({n} blocks, {total} B): {line}");
        }
    }
    // the watched tasks' live blocks (32 B and up) by the milestone they were made after, and the sizes of those of the oldest two:
    // a leak keeps old milestones' blocks for good, a bounded list lets them go
    for t in 0..TASKS {
        let h = HANDLES[t].load(Ordering::Relaxed);
        if h == 0 {
            continue;
        }
        let name = unsafe {
            let p = esp_idf_svc::sys::pcTaskGetName(h as _);
            if p.is_null() { "?" } else { core::ffi::CStr::from_ptr(p).to_str().unwrap_or("?") }
        };
        if name != "ft4_slot" && name != "ft4_cells1" {
            continue;
        }
        let mut by_ph = [(0usize, 0usize); 64];
        let mut overflow = 0usize;
        for i in 0..LIVE {
            if LIVE_PTR[i].load(Ordering::Relaxed) != 0 && LIVE_TASK[i].load(Ordering::Relaxed) == t {
                let ph = LIVE_PHASE[i].load(Ordering::Relaxed);
                if ph < 64 {
                    by_ph[ph].0 += 1;
                    by_ph[ph].1 += LIVE_SZ[i].load(Ordering::Relaxed);
                } else {
                    overflow += 1;
                }
            }
        }
        let mut line = std::string::String::new();
        for (ph, (n, b)) in by_ph.iter().enumerate() {
            if *n > 0 {
                use core::fmt::Write;
                let _ = write!(line, "m{ph}:{n}/{b}B ");
            }
        }
        let used = (0..LIVE).filter(|&i| LIVE_PTR[i].load(Ordering::Relaxed) != 0).count();
        log::info!("[alloc-probe] {label}: by milestone {name}: {line}(table {used}/{LIVE}, beyond 64: {overflow})");
        // the sizes of the blocks made in milestones 1 and 2 (the first two slot-end periods): still here much later, they are kept
        let mut sz: [usize; 32] = [0; 32];
        let mut k = 0;
        for i in 0..LIVE {
            if k < 32
                && LIVE_PTR[i].load(Ordering::Relaxed) != 0
                && LIVE_TASK[i].load(Ordering::Relaxed) == t
                && matches!(LIVE_PHASE[i].load(Ordering::Relaxed), 1 | 2)
            {
                sz[k] = LIVE_SZ[i].load(Ordering::Relaxed);
                k += 1;
            }
        }
        if k > 0 {
            sz[..k].sort_unstable();
            log::info!("[alloc-probe] {label}: {name} blocks from m1-m2 still live: {:?}", &sz[..k]);
        }
    }
    // the 91-byte blocks made two milestones or more ago and still live, with where they were made (`addr2line -e <elf>` the PCs)
    let now = PHASE.load(Ordering::Relaxed);
    let mut shown = 0;
    for i in 0..BT_N {
        let a = BT_ADDR[i].load(Ordering::Relaxed);
        let ph = BT_PHASE[i].load(Ordering::Relaxed);
        if a == 0 || ph + 2 > now || shown >= 6 {
            continue;
        }
        shown += 1;
        let mut line = std::string::String::new();
        for d in 0..BT_DEPTH {
            let pc = BT_PC[i][d].load(Ordering::Relaxed);
            if pc != 0 {
                use core::fmt::Write;
                let _ = write!(line, "0x{pc:08x} ");
            }
        }
        log::info!("[alloc-probe] {label}: 91 B at {a:#x} from m{ph} still live, made at: {line}");
    }
}
