//! `defmt` over UDP: the frames go into a ring while the code runs, and `net_task` sends the ring's bytes to the PC as datagrams.
//!
//! Why: this probe is a USB *host*, so the Pico's one USB port is not a serial console; there is no SWD wiring assumed either. The
//! Wi-Fi chip is the way out (the S3 boards' `udp_log` did the same: `mfsk-app-shared/src/udp_log.rs`).
//!
//! A frame is all or nothing: a frame that does not fit the ring is dropped whole (counted in [`dropped`]), so the stream
//! the PC reads never has a half frame from this side; `defmt`'s rzcobs frames end with a zero byte, so a datagram the network
//! loses costs the frames it held and the decoder finds the next boundary. Read it on the PC with
//! `socat -u UDP-RECV:9999 - | defmt-print -e target/thumbv8m.main-none-eabihf/release/rp2350-usbhost-probe`.
//!
//! The ring holds what is logged before Wi-Fi is up (the USB enumeration may be done by then). Single core: the ring is only touched
//! inside a critical section. A burst of hundreds of datagrams in a few milliseconds took the S3 off its network once
//! (`embedded-poc/CLAUDE.md`, "Debugging this at all"): [`take`] hands out at most [`DATAGRAM`] bytes a call and the caller paces itself.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// The ring's size in bytes. A QDX's configuration descriptor logged as hex is about 600 B.
const RING: usize = 16 * 1024;
/// The most bytes [`take`] returns at once: a datagram well under the MTU.
pub const DATAGRAM: usize = 512;

struct Ring {
    buf: UnsafeCell<[u8; RING]>,
    head: UnsafeCell<usize>, // next write
    tail: UnsafeCell<usize>, // next read
    frame_start: UnsafeCell<usize>,
    overflow: UnsafeCell<bool>,
}
// SAFETY: every access is inside a critical section (see `with`).
unsafe impl Sync for Ring {}

static R: Ring = Ring {
    buf: UnsafeCell::new([0; RING]),
    head: UnsafeCell::new(0),
    tail: UnsafeCell::new(0),
    frame_start: UnsafeCell::new(0),
    overflow: UnsafeCell::new(false),
};
static DROPPED: AtomicU32 = AtomicU32::new(0);

/// Frames dropped because the ring was full.
pub fn dropped() -> u32 {
    DROPPED.load(Ordering::Relaxed)
}

fn used(h: usize, t: usize) -> usize {
    (h + RING - t) % RING
}

/// Up to [`DATAGRAM`] bytes of whole-frame stream, in order. Empty when there is nothing.
pub fn take(out: &mut [u8; DATAGRAM]) -> usize {
    critical_section::with(|_| unsafe {
        let (h, t) = (*R.head.get(), *R.tail.get());
        let n = used(h, t).min(DATAGRAM);
        for (i, o) in out.iter_mut().enumerate().take(n) {
            *o = (*R.buf.get())[(t + i) % RING];
        }
        *R.tail.get() = (t + n) % RING;
        n
    })
}

static TAKEN: AtomicBool = AtomicBool::new(false);
static mut RESTORE: critical_section::RestoreState = critical_section::RestoreState::invalid();
static mut ENCODER: defmt::Encoder = defmt::Encoder::new();

fn push(bytes: &[u8]) {
    // inside the logger's critical section
    unsafe {
        if *R.overflow.get() {
            return;
        }
        let (h, t) = (*R.head.get(), *R.tail.get());
        // keep one byte free so that full and empty differ
        if RING - 1 - used(h, t) < bytes.len() {
            *R.overflow.get() = true;
            return;
        }
        for (i, b) in bytes.iter().enumerate() {
            (*R.buf.get())[(h + i) % RING] = *b;
        }
        *R.head.get() = (h + bytes.len()) % RING;
    }
}

#[defmt::global_logger]
struct Logger;

unsafe impl defmt::Logger for Logger {
    fn acquire() {
        // SAFETY: released in `release`, on the same path
        let restore = unsafe { critical_section::acquire() };
        if TAKEN.swap(true, Ordering::Relaxed) {
            panic!("defmt logger taken reentrantly");
        }
        unsafe {
            RESTORE = restore;
            *R.frame_start.get() = *R.head.get();
            *R.overflow.get() = false;
            (*core::ptr::addr_of_mut!(ENCODER)).start_frame(push);
        }
    }

    unsafe fn flush() {}

    unsafe fn release() {
        unsafe {
            (*core::ptr::addr_of_mut!(ENCODER)).end_frame(push);
            if *R.overflow.get() {
                // the frame did not fit: drop all of it
                *R.head.get() = *R.frame_start.get();
                DROPPED.fetch_add(1, Ordering::Relaxed);
            }
            TAKEN.store(false, Ordering::Relaxed);
            critical_section::release(RESTORE);
        }
    }

    unsafe fn write(bytes: &[u8]) {
        unsafe { (*core::ptr::addr_of_mut!(ENCODER)).write(bytes, push) }
    }
}
