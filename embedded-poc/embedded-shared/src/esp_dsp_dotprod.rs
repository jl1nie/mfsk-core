//! esp-dsp backend for `mfsk_core::engine::dsp::dotprod` — issue #307.
//!
//! Satisfies the `dotprod-extern` hook with `dsps_dotprod_f32_aes3`,
//! the LX7 PIE (4-wide f32) dot product. Same extern-hook shape
//! `esp_dsp_fft` uses for `mfsk_core_make_default_fft_planner`, and the
//! same hand-written `extern "C"` declaration approach — esp-idf-sys's
//! bindgen doesn't cover esp-dsp's headers, so we declare the one
//! symbol we need.
//!
//! ## Why `dsps_dotprod_f32_aes3` and not `dsps_fird_f32_aes3`
//!
//! `docs/notes/FST4_DDC_DESIGN.md` §4.5 planned a whole-FIR-stage
//! replacement, because esp-dsp's `fir_f32_t` owns a delay line and
//! would duplicate `FirStage`'s own state. `dsps_dotprod_f32` is
//! stateless, so that objection doesn't apply, and the narrower seam
//! reaches somewhere the stage-level one could not:
//! `PolyphaseResampler`'s per-output tap-phase rotation is not integer
//! decimation and `dsps_fird_f32` cannot express it — and the wideband
//! FST4 cascade is *entirely* polyphase, with no integer stages at all.
//!
//! Note also that `dsps_dotprode_f32` (the strided variant, which would
//! have suited interleaved complex data) ships **no `_aes3_` version**
//! — only ansi/ae32/arp4. Planar-with-contiguous-taps is the layout
//! that gets PIE on this chip, which is exactly what `FirStage` and
//! `PolyphaseResampler` already use.
//!
//! ## Alignment
//!
//! `dsps_dotprod_f32_aes3`'s own assembly checks `len % 4 == 0` **and**
//! 16-byte alignment on both pointers, and branches to its scalar body
//! when either fails. So this backend is safe to call on any slice
//! pair — unlike `esp_dsp_fft`, where misalignment corrupted a TLSF
//! block header. Measured on real CoreS3 (`dotprod-bench`), against the
//! portable Rust loop, 20 000 iterations:
//!
//! | depth | portable | aes3 misaligned | aes3 aligned |
//! |---|---:|---:|---:|
//! | 107 | 6733 ns | 1985 ns (3.4x) | 905 ns (7.4x) |
//! | 288 | 18052 ns | 4986 ns (3.6x) | 2031 ns (8.9x) |
//! | 422 | 26432 ns | 7255 ns (3.6x) | 2881 ns (9.2x) |
//!
//! The misaligned column is the one that applies today:
//! `PolyphaseResampler`'s window start advances by a Bresenham carry,
//! so the history pointer lands on an arbitrary 4-byte offset.
//!
//! ## Why the remaining ~2.5x was costed and declined (2026-08-22)
//!
//! Measured the non-dot floor of each stage directly, by stubbing this
//! function to return without computing:
//!
//! - wideband DDC: **905 ms** of its 1976 ms is *not* dot product. So
//!   the dots went 2496 ms (portable) -> 1071 ms here, an in-situ 2.33x
//!   — and aligning them would give 1976 -> ~1330 ms, **1.49x**.
//! - per-candidate `ddc_refine`: the same accounting puts its non-dot
//!   floor near 240 ms of 314 ms, so alignment is worth ~**1.17x**
//!   there.
//!
//! The 1.49x lands on the DDC, which is the one stage that can run
//! *during* capture (WSPR ships exactly this: `wspr_app`'s `ddc_loop`
//! -> `DDC_READY_IDX` -> `scan_loop`), so it does not come out of the
//! post-slot budget at all — at 1976 ms per 60 s slot it is a 3% duty
//! cycle. The stage that actually binds the monitor deadline is
//! per-candidate refine, where alignment is worth ~5% (905 -> 860 ms
//! per candidate, 43 -> ~45 candidates in a 45 s deadline).
//!
//! Against that: the fast path needs *both* pointers 16-byte aligned,
//! and the moving window start means fixing it requires four
//! pre-shifted tap tables per phase — **168 KB for the wideband coarse
//! cascade** (L=64) against ~190 KB of free internal DRAM. Copying each
//! window into an aligned scratch instead gives back roughly a third of
//! the gain. Neither is worth 5% on the binding stage, so dual-core
//! (#327) was taken first. Revisit if the DDC's duty cycle ever becomes
//! the constraint.

/// Below this length the FFI hop costs more than it saves; the portable
/// loop wins. `dotprod-bench`'s shortest measured depth is 107, where
/// the backend is already ~3.4x ahead, so the exact crossover is well
/// below anything this crate's DSP actually uses — this guard exists
/// for correctness of the general contract, not as a tuned threshold.
const MIN_FFI_LEN: usize = 16;

use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// Make [`mfsk_core_dotprod_f32`] return without computing anything.
///
/// **A measurement tool, not a knob.** Every stage built on `dot_f32`
/// is part dot product and part bookkeeping — history stores, window
/// bounds, the per-output call — and the only way to know the split is
/// to remove one side and re-time the whole. Stubbing the dot is how
/// this module's own "why the remaining ~2.5x was costed and declined"
/// numbers were obtained (2026-08-22); this makes the technique a
/// switch instead of a local edit, so the two arms can be timed in one
/// run and cannot drift apart between builds.
///
/// The results are garbage while it is on. Callers are benches.
///
/// Costs one relaxed load per call in the normal path — a few cycles
/// against the ~330 a 165-tap dot takes, and it is on both arms of any
/// comparison made with it.
static DOT_STUB: AtomicBool = AtomicBool::new(false);

/// Turn the stub on or off, returning the previous state.
pub fn set_dot_stub(on: bool) -> bool {
    DOT_STUB.swap(on, Ordering::Relaxed)
}

/// How many `dot_f32` calls actually reach the PIE path, split by which
/// precondition failed.
///
/// `dsps_dotprod_f32_aes3` selects its scalar body unless **both**
/// pointers are 16-byte aligned and `len % 4 == 0`, and it does so
/// silently — from the caller there is no difference but a 2.3x one in
/// wall-clock (measured on a CoreS3: 7 900 vs 18 080 ps/tap,
/// `docs/historical/FT4_BENCHMARK_LOG.md` §27). Every consumer of `dot_f32` has
/// therefore been guessing about its own hot loop.
///
/// `ft4::ddc`'s FIR turned out to fail the length test on every call
/// (199 and 263 taps) and was fixed by padding plus per-phase tap
/// tables. `engine::sync2d`'s coherent scorer is the other big
/// consumer and has never been checked: its length is fine (a Costas
/// block is `4 · ds_spb · 2` = 256 f32 for FT4) but both its operands
/// are plain `Vec<f32>`, so neither is guaranteed past 4-byte
/// alignment. These counters are how that stops being a guess.
///
/// Two relaxed atomics per call, on a path that is already an FFI hop.
static DOT_FAST: AtomicUsize = AtomicUsize::new(0);
static DOT_SLOW_ALIGN: AtomicUsize = AtomicUsize::new(0);
static DOT_SLOW_LEN: AtomicUsize = AtomicUsize::new(0);

/// `(fast, slow_because_alignment, slow_because_length)`.
///
/// A call failing both is counted under length, which is the one a
/// caller can always fix; alignment is the harder half.
pub fn dotprod_path_report() -> (usize, usize, usize) {
    (
        DOT_FAST.load(Ordering::Relaxed),
        DOT_SLOW_ALIGN.load(Ordering::Relaxed),
        DOT_SLOW_LEN.load(Ordering::Relaxed),
    )
}

unsafe extern "C" {
    /// `*dest = Σ src1[i]·src2[i]`, `i ∈ [0, len)`.
    ///
    /// Falls back internally to the scalar `ae32` body unless
    /// `len % 4 == 0` and both pointers are 16-byte aligned — see the
    /// module doc comment.
    fn dsps_dotprod_f32_aes3(src1: *const f32, src2: *const f32, dest: *mut f32, len: i32) -> i32;
}

/// Backend for `mfsk_core::engine::dsp::dotprod::dot_f32`.
///
/// The linker binds this to the `dotprod-extern` hook; exactly one
/// definition may exist in the dependency closure.
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_dotprod_f32(a: &[f32], b: &[f32]) -> f32 {
    if DOT_STUB.load(Ordering::Relaxed) {
        return 0.0;
    }
    let n = a.len().min(b.len());
    if n < MIN_FFI_LEN {
        return mfsk_core::engine::dsp::dotprod::dot_f32_portable(&a[..n], &b[..n]);
    }
    if n % 4 != 0 {
        DOT_SLOW_LEN.fetch_add(1, Ordering::Relaxed);
    } else if (a.as_ptr() as usize) % 16 != 0 || (b.as_ptr() as usize) % 16 != 0 {
        DOT_SLOW_ALIGN.fetch_add(1, Ordering::Relaxed);
    } else {
        DOT_FAST.fetch_add(1, Ordering::Relaxed);
    }
    let mut out = 0.0f32;
    // SAFETY: both pointers are valid for `n` f32 reads (taken from
    // slices, length clamped to the shorter), `out` is a valid
    // single-f32 destination, and the callee only reads/writes within
    // those bounds. It imposes no alignment precondition — misalignment
    // selects its scalar path rather than misbehaving.
    unsafe {
        dsps_dotprod_f32_aes3(a.as_ptr(), b.as_ptr(), &mut out, n as i32);
    }
    out
}

/// esp-dsp's `image2d_t` (`dsp_types.h`).
#[repr(C)]
struct Image2d {
    data: *mut core::ffi::c_void,
    step_x: i32,
    step_y: i32,
    stride_x: i32,
    stride_y: i32,
    size_x: i32,
    size_y: i32,
}

unsafe extern "C" {
    /// `*out = (sum in x filter + 2^(shift-1)) >> shift`, truncated to `i16` (`dspi_dotprod_s16_ansi.c`). Its PIE body runs for step
    /// 1, `count_y >= 4` and the filter's stride equal to `count_x`, and is **right only for a row a multiple of 32 long**: 144 x 4
    /// returned -4 259 for -7 364 where 64 x 9, 96 x 6 and 32 x 18 returned it (bench, 2026-11-30); the input may be unaligned, the
    /// filter is loaded 16 bytes at a time.
    fn dspi_dotprod_s16_aes3(in_image: *mut Image2d, filter: *mut Image2d, out: *mut i16, count_x: i32, count_y: i32, shift: i32) -> i32;
}

/// Backend for `mfsk_core::engine::dsp::dotprod::dot_i16`: `b` the table (16-byte aligned for the PIE path), `a` any. A length that
/// is a multiple of 64, from 256 to 1 024, goes to the PIE body as 64 x (n / 64), in two calls because it returns 16 bits: first at a
/// shift of 24, then at the one that leaves 14 bits of the sum. **A shift of 26 or more returns a wrong value** (the bench by shift,
/// 2026-11-30: 1 to 24 exact, 26 / 28 / 30 gave 16 384 / 4 096 / 1 024 for 0), so a sum must stay under 2^39 at 24: `b` at most
/// 2^14 in magnitude (the FT4 cells' Q14 tables) and `n` at most 1 024 (n x 2^15 x 2^14 < 2^39); anything else is the portable loop,
/// as is a caller's table larger than Q14, which this cannot see: the contract is the caller's. 1.14 us a call for 576 on the CoreS3
/// (the portable loop: 31-45 us).
#[unsafe(no_mangle)]
pub extern "Rust" fn mfsk_core_dotprod_i16(a: &[i16], b: &[i16]) -> i64 {
    let n = a.len().min(b.len());
    if !(256..=1024).contains(&n) || n % 64 != 0 || (b.as_ptr() as usize) % 16 != 0 {
        return mfsk_core::engine::dsp::dotprod::dot_i16_portable(&a[..n], &b[..n]);
    }
    let (cx, cy) = (64i32, (n / 64) as i32);
    let img = |p: *const i16| Image2d {
        data: p as *mut core::ffi::c_void,
        step_x: 1,
        step_y: 1,
        stride_x: cx,
        stride_y: cy,
        size_x: cx,
        size_y: cy,
    };
    let call = |shift: i32| -> i64 {
        let (mut x, mut w, mut out) = (img(a.as_ptr()), img(b.as_ptr()), 0i16);
        // SAFETY: both images cover `n` valid i16 (64 x n/64, stride 64); `out` is one valid i16
        unsafe { dspi_dotprod_s16_aes3(&mut x, &mut w, &mut out, cx, cy, shift) };
        i64::from(out)
    };
    const TOP: i32 = 24;
    let coarse = call(TOP);
    let bits = 64 - coarse.unsigned_abs().leading_zeros() as i32 + TOP;
    let s2 = (bits - 14).clamp(1, TOP);
    call(s2) << s2
}
