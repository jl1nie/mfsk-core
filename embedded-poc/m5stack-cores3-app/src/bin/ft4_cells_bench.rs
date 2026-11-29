//! FT4 cells flow, one candidate's cost on the CoreS3 (plan F2, gate G3 of `docs/notes/FT4_CELLS_DESIGN.md`): `refine`, `direct_cs`
//! and the ladder (`Ft4CellsWorker::decode_candidate`, whose time less the first two is the ladder's) for each of the 30
//! candidates the host's search gives on `ft4_golden_audio.bin`, and whether each decodes what the host decodes. The search and the
//! producer are not on the board yet (no esp-dsp 1152-point FFT): the candidates are the host's, baked below
//! (`tests/ft4_cells.rs::ft4_cells_bench_candidates`).
//!
//! Run on a PSRAM stack, as the app's decode task is (`board::spawn_named_psram`), with the audio copied to RAM, as a slot is.
//! One pass, one core. Logs only through `embedded-poc/scripts/capture.sh`.
//!
//! **Predictions, written before the first run** (2026-11-29): a direct DFT step (one sample of one tone: a complex phasor update
//! and a real-times-complex accumulate, ~10 FP operations) ~50 ns at 240 MHz, so `direct_cs` (103 x 4 x 576 = 237 k steps) 6-12 ms,
//! `refine` (9 hypotheses x 16 x 4 x 576 = 332 k) 8-17 ms, the ladder ~10 ms (the board's FT4 receiver: symbol spectra + LLR + BP
//! 9.9 ms, of which BP 6.6), so **25-40 ms a candidate**, 30 candidates 0.75-1.2 s on one core against the 1 225 ms budget.
//! Stop rule: 25 % off the prediction means the design is reconsidered before any more board work.
//!
//! **That run** (log `logs/ft4_cells_bench_2026-11-29.log`): `direct_cs` 36.6 ms, `refine` 49.3 ms, ladder 8.8 ms, a candidate 94.7 ms; the
//! stop rule fired (`FT4_CELLS_DESIGN.md` section 10). **Second run, predictions before it** (2026-11-29): the refinement is now 16 DFTs at
//! one tone and a separated grid (section 11), and the DFT two esp-dsp PIE dot products a tone and symbol against phasor tables made once a
//! carrier (`FT4_BENCHMARK_LOG.md` section 27 measured that kernel at 7.9 ns a tap aligned): `direct_cs` 474 k taps ~3.7 ms + the f32 loads
//! and the tables, **4-6 ms**; `refine` 18 k taps + one table + ~600 sin / cos, **1-2 ms**; the ladder ~9 ms as before; **a candidate 14-17
//! ms, 30 of them 0.4-0.5 s on one core**. Every dot product on the PIE path (the counters below).
//!
//! **Second run** (`logs/ft4_cells_bench_v2_2026-11-29.log`): `refine` 6.6 ms, `direct_cs` 16.3 ms, ladder 1.1 ms, a candidate 24.0 ms, 30 in
//! 0.72 s; all 51 320 dot products on the PIE path; 40 % over the prediction. **Third run, one change: the DFT's memory in internal DRAM**
//! (`DftScratch::in_buffer`; each 2 304 B table was over `SPIRAM_MALLOC_ALWAYSINTERNAL` = 2 048 and so in PSRAM). Predictions before it:
//! `direct_cs` 6-8 ms, `refine` 2-4 ms, a candidate 9-13 ms. The audio stays in PSRAM, as a slot's does.
//!
//! **Third run**: `refine` 5.1, `direct_cs` 10.0, ladder 1.4, a candidate 16.4 ms, 30 in 0.49 s. **Fourth run, the front end added**
//! (`front_end`: the board's 1152-point FFT against the host port, the producer, the search). Predictions before it: the FFT within a few
//! LSB of the host port, 0.2-0.4 ms a transform, the producer 25-50 ms for the slot's 126 transforms, the search (a top 360) 20-60 ms,
//! its 30 candidates the host's (or one or two off where the FFT's LSB move a score).
//!
//! **Fourth run** (`_v4_`): the FFT 1.9 ms a transform and 63 LSB from the host port, the producer 386 ms for the slot, the search 135 ms, the
//! top 15 candidates at the host's positions with scores a few units off. **Fifth run, two changes and a measurement**: the mixed-radix
//! scratch reserved and the 1152 plan's rows and twiddles in internal DRAM; the search reading rows outer, carriers inner (the store is in
//! PSRAM); the cells of the board's FFT against those of the host port. Predictions before it: the transform 0.3-0.6 ms, the producer
//! 50-100 ms, the search 30-70 ms, the cells within one half-dB unit where they differ, most not differing.
//!
//! **Fifth run** (`_v5_`): neither change moved the time (the transform 1.8 ms, the producer 350 ms, the search 133 ms): both causes were
//! guessed, not measured. 42 % of the cells differ from the host port's, 7 104 by 3 half-dB or more, the worst 46. **Sixth run: the stages
//! timed alone, predicted from the code first** (esp-dsp `dsps_fft2r_sc16_aes3.S`: 4 butterflies a 9-14 cycle iteration; the plan's
//! `fft_9`: 9 sin / cos pairs a call, 128 calls a transform). Predictions, us a transform: kernel 128 x 9 50-60, bit reversal x 9 ~40,
//! twiddles ~60, **`fft_9` x 128 1 600-3 100 (85-95 % of the transform)**, with precomputed twiddles under 100; the search's scoring
//! alone 50-80 ms of its 133 (the heap under 5 %); the board's own candidates decode the host's 12 or within one.
//!
//! **Sixth run** (`_v6_`): kernel 61 us (predicted 50-60), bit reversal 83, twiddles 265 (this bench's arrays on the heap, PSRAM), `fft_9`
//! 371 and 360 with its twiddles precomputed (predicted 1 600-3 100: the sin / cos of the constant angles are folded at compile time);
//! the stages sum to ~780 of the transform's 1 814 us. The scoring 126 of the search's 132 ms. The board's own candidates decode the same
//! 12 messages: the FFT's rounding moves no decode. **Seventh run: the plan's other parts and the scoring's memory, predicted first**:
//! the reshape 30-60 us, the column gather / scatter 100-200, the output rounding by `f32::round` (a libm `roundf` each, 2 304) 500-1 000
//! and by a cast 50-100; the scoring on a copy of the store in internal DRAM 3x faster than in PSRAM if it is memory-bound, the same if not.
//!
//! Build: `cargo build --release --bin ft4-cells-bench`.

use mfsk_core::ft4::cells::{
    DFT_SCRATCH_F32, DftScratch, Ft4CellsCand, Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, ft4_gain_shift_for_peak, search,
};
use num_complex::Complex;
use mfsk_core::msg::wsjt77::unpack77;

const GOLDEN_AUDIO: &[u8] = include_bytes!("../../../assets/ft4_golden_audio.bin");

/// `(carrier bin, row0, score, what the host decodes or "")`: the host's top 30 on `ft4_golden_audio.bin`.
const CANDS: [(usize, i64, i32, &str); 30] = [
    (110, 32, 2133, "KB0VHA KA1YQC R 539 MA"),
    (222, 30, 1635, "WD9IGY KX1X 73"),
    (198, 33, 1610, "VE3LON K7RL R 549 WA"),
    (262, 10, 1441, "K4SQC VE3RX RR73"),
    (157, 14, 1378, "CQ RU N9OY EN43"),
    (288, 21, 1326, "CQ RU WS4WW FM17"),
    (270, 6, 1290, "CQ RU W1QA FN32"),
    (54, 18, 1282, "CQ RU AB5XS EM12"),
    (246, 10, 1040, "NI6G W7DRW 569 AZ"),
    (28, 12, 958, "N1TRK N4FKH 569 VA"),
    (41, 3, 890, "N1TRK KB7RUQ RR73"),
    (50, 8, 880, ""),
    (222, 20, 826, ""),
    (183, 29, 810, "K1JT WB4HXE 559 GA"),
    (110, 6, 768, ""),
    (199, 21, 678, ""),
    (69, 25, 666, ""),
    (155, 41, 661, ""),
    (270, 15, 631, ""),
    (198, 3, 626, ""),
    (157, 4, 618, ""),
    (261, 68, 602, ""),
    (54, 66, 601, ""),
    (270, -4, 591, ""),
    (216, 25, 581, ""),
    (286, 47, 575, ""),
    (232, 6, 562, ""),
    (153, 7, 560, ""),
    (39, 55, 517, ""),
    (205, 37, 514, ""),
];

/// [`DFT_SCRATCH_F32`] f32 of internal DRAM at a 16-byte boundary, for the life of the program.
fn internal_scratch() -> &'static mut [f32] {
    let bytes = DFT_SCRATCH_F32 * 4;
    // SAFETY: a plain allocation; the pointer is checked, never freed (the bench runs once)
    let p = unsafe {
        esp_idf_svc::sys::heap_caps_aligned_alloc(16, bytes, esp_idf_svc::sys::MALLOC_CAP_INTERNAL | esp_idf_svc::sys::MALLOC_CAP_8BIT)
    } as *mut f32;
    assert!(!p.is_null(), "ft4-cells-bench: {bytes} B of internal DRAM");
    log::info!("ft4-cells-bench: DFT scratch {bytes} B internal at {p:p}");
    // SAFETY: `bytes` bytes, aligned to 16, exclusively ours from here on
    unsafe { core::slice::from_raw_parts_mut(p, DFT_SCRATCH_F32) }
}

fn now_us() -> i64 {
    // SAFETY: no arguments.
    unsafe { esp_idf_svc::sys::esp_timer_get_time() }
}

unsafe extern "C" {
    fn dsps_fft2r_sc16_aes3_(data: *mut i16, n: i32, w: *mut i16) -> i32;
    fn dsps_bit_rev_sc16_ansi(data: *mut i16, n: i32) -> i32;
    static mut dsps_fft_w_table_sc16: *mut i16;
}

/// The 1152-point plan's stages, each timed alone (the plan's own code, taken apart): the 128-point esp-dsp kernel x 9, its bit
/// reversal x 9, the twiddle products, the 9-point DFTs x 128 as written (`fft_9`, a sin / cos pair per twiddle per call) and with
/// the twiddles precomputed.
fn fft_stages() {
    use mfsk_core::engine::dsp::fft_mixed_1152_sc16::{build_twiddles, fft_9};
    use num_complex::Complex32;
    const R: i64 = 20;
    #[repr(C, align(16))]
    struct Rows([Complex<i16>; 1152]);
    let mut rows = Box::new(Rows([Complex::new(100i16, -50); 1152]));
    let t0 = now_us();
    for _ in 0..R {
        for r in 0..9 {
            // SAFETY: 128 complex i16 at a 16-byte boundary; the global table is made for 256 (the plan's `ensure_table`)
            unsafe { dsps_fft2r_sc16_aes3_(rows.0[r * 128..].as_mut_ptr() as *mut i16, 128, dsps_fft_w_table_sc16) };
        }
    }
    let kern = (now_us() - t0) as f64 / R as f64;
    let t0 = now_us();
    for _ in 0..R {
        for r in 0..9 {
            // SAFETY: as above
            unsafe { dsps_bit_rev_sc16_ansi(rows.0[r * 128..].as_mut_ptr() as *mut i16, 128) };
        }
    }
    let brev = (now_us() - t0) as f64 / R as f64;
    let tw = build_twiddles();
    let mut m = vec![Complex32::new(0.0, 0.0); 1152];
    let t0 = now_us();
    for _ in 0..R {
        for (i, c) in rows.0.iter().enumerate() {
            m[i] = Complex32::new(c.re as f32, c.im as f32) * tw[i];
        }
        core::hint::black_box(&m);
    }
    let twid = (now_us() - t0) as f64 / R as f64;
    let mut col = [Complex32::new(0.5, -0.25); 9];
    let t0 = now_us();
    for _ in 0..R {
        for _ in 0..128 {
            fft_9(core::hint::black_box(&mut col));
        }
    }
    let f9 = (now_us() - t0) as f64 / R as f64;
    // the same 9-point DFT with its four twiddles made once
    let w9: [Complex32; 5] = core::array::from_fn(|i| {
        let a = -core::f32::consts::TAU * i as f32 / 9.0;
        Complex32::new(a.cos(), a.sin())
    });
    let t0 = now_us();
    for _ in 0..R {
        for _ in 0..128 {
            fft_9_table(core::hint::black_box(&mut col), &w9);
        }
    }
    let f9t = (now_us() - t0) as f64 / R as f64;
    process_rest();
    log::info!(
        "ft4-cells-bench: 1152 plan stages, us a transform: kernel 128 x 9 {kern:.0}, bit reversal x 9 {brev:.0}, twiddles {twid:.0}, fft_9 x 128 {f9:.0} (with precomputed twiddles {f9t:.0})"
    );
}

/// `n` of `T` in internal DRAM at a 16-byte boundary, zeroed, for the life of the program.
fn internal<T: Copy>(n: usize) -> &'static mut [T] {
    let bytes = n * core::mem::size_of::<T>();
    // SAFETY: a zeroed allocation of `bytes`, checked, never freed; `T: Copy` with an all-zero value for the types used here
    let p = unsafe {
        esp_idf_svc::sys::heap_caps_aligned_calloc(16, 1, bytes, esp_idf_svc::sys::MALLOC_CAP_INTERNAL | esp_idf_svc::sys::MALLOC_CAP_8BIT)
    } as *mut T;
    assert!(!p.is_null(), "ft4-cells-bench: {bytes} B internal");
    unsafe { core::slice::from_raw_parts_mut(p, n) }
}

/// The rest of `Plan1152Sc16::process`, in internal DRAM as the plan's buffers are: the input reshape, the outer stage's column gather
/// and scatter (with `fft_9` replaced by nothing), the output rounding by `f32::round` and by a cast.
fn process_rest() {
    use num_complex::Complex32;
    const R: i64 = 20;
    let buf: &mut [Complex<i16>] = internal(1152);
    let rows: &mut [Complex<i16>] = internal(1152);
    let m: &mut [Complex32] = internal(1152);
    for (i, b) in buf.iter_mut().enumerate() {
        *b = Complex::new((i as i16).wrapping_mul(37), -(i as i16));
    }
    let t0 = now_us();
    for _ in 0..R {
        for n1 in 0..128 {
            for n2 in 0..9 {
                rows[n2 * 128 + n1] = buf[9 * n1 + n2];
            }
        }
        core::hint::black_box(&rows);
    }
    let reshape = (now_us() - t0) as f64 / R as f64;
    for (i, v) in m.iter_mut().enumerate() {
        *v = Complex32::new(i as f32 * 0.7 - 300.0, 200.0 - i as f32 * 0.3);
    }
    let mut col = [Complex32::new(0.0, 0.0); 9];
    let t0 = now_us();
    for _ in 0..R {
        for k1 in 0..128 {
            for k2 in 0..9 {
                col[k2] = m[k2 * 128 + k1];
            }
            core::hint::black_box(&mut col);
            for k2 in 0..9 {
                m[k2 * 128 + k1] = col[k2];
            }
        }
    }
    let gather = (now_us() - t0) as f64 / R as f64;
    let t0 = now_us();
    for _ in 0..R {
        for k2 in 0..9 {
            for k1 in 0..128 {
                let c = m[k2 * 128 + k1];
                let re = c.re.round().clamp(i16::MIN as f32, i16::MAX as f32) as i16;
                let im = c.im.round().clamp(i16::MIN as f32, i16::MAX as f32) as i16;
                buf[128 * k2 + k1] = Complex::new(re, im);
            }
        }
        core::hint::black_box(&buf);
    }
    let round = (now_us() - t0) as f64 / R as f64;
    // half away from zero, as `f32::round`, by a truncating cast: the same values inside i16's range
    let cast = |x: f32| -> i16 { (if x >= 0.0 { x + 0.5 } else { x - 0.5 }).clamp(i16::MIN as f32, i16::MAX as f32) as i16 };
    let mut same = true;
    let t0 = now_us();
    for _ in 0..R {
        for k2 in 0..9 {
            for k1 in 0..128 {
                let c = m[k2 * 128 + k1];
                let v = Complex::new(cast(c.re), cast(c.im));
                same &= v == buf[128 * k2 + k1];
                buf[128 * k2 + k1] = v;
            }
        }
        core::hint::black_box(&buf);
    }
    let round_cast = (now_us() - t0) as f64 / R as f64;
    log::info!(
        "ft4-cells-bench: 1152 plan, the rest, us a transform: input reshape {reshape:.0}, column gather + scatter {gather:.0}, output f32::round {round:.0}, by a cast {round_cast:.0} (same values: {same})"
    );
}

/// The search's scoring (`search::score_at`'s arithmetic over every position) on `rows` (row-major, `row_len` bytes a row, `n` rows).
fn score_replica(rows: &[u8], row_len: usize, n: usize, first: usize) -> i64 {
    const COSTAS: [(usize, [usize; 4]); 4] = [(0, [0, 1, 3, 2]), (33, [1, 0, 2, 3]), (66, [2, 3, 1, 0]), (99, [3, 2, 0, 1])];
    let mut sum = 0i64;
    for r0 in -4i64..=70 {
        for b in 10usize..=288 {
            let mut s = 0i32;
            for (start, pat) in COSTAS {
                for (i, &tone) in pat.iter().enumerate() {
                    let r = r0 + (2 * (start + i)) as i64;
                    if r < 0 || r as usize >= n {
                        continue;
                    }
                    let row = &rows[r as usize * row_len..(r as usize + 1) * row_len];
                    let at = |t: usize| i32::from(row[b - first + 2 * t]);
                    s += 4 * at(tone) - (at(0) + at(1) + at(2) + at(3));
                }
            }
            sum += i64::from(s);
        }
    }
    sum
}

/// `fft_9` with its twiddles `w9[b c]` (b, c < 3) given, not computed: what the plan's 9-point step costs without the sin / cos.
fn fft_9_table(x: &mut [num_complex::Complex32; 9], w9: &[num_complex::Complex32; 5]) {
    use mfsk_core::engine::dsp::fft_15::fft_3;
    use num_complex::Complex32;
    let mut inner = [[Complex32::new(0.0, 0.0); 3]; 3];
    for (b, row) in inner.iter_mut().enumerate() {
        let mut t = [x[b], x[3 + b], x[6 + b]];
        fft_3(&mut t);
        *row = t;
    }
    for c in 0..3 {
        let mut t = [Complex32::new(0.0, 0.0); 3];
        for (b, tb) in t.iter_mut().enumerate() {
            *tb = inner[b][c] * w9[b * c];
        }
        fft_3(&mut t);
        for (d, &v) in t.iter().enumerate() {
            x[c + 3 * d] = v;
        }
    }
}

/// The host port of the 1152-point sc16 FFT as an `Fft16`, to make the host's cells on the board.
struct HostPort(mfsk_core::engine::dsp::fft_mixed_1152_sc16::Plan1152Sc16);

impl mfsk_core::engine::fft::Fft16 for HostPort {
    fn process(&self, buf: &mut [Complex<i16>]) {
        self.0.process(buf);
    }
    fn len(&self) -> usize {
        1152
    }
}

/// The board's 1152-point sc16 FFT against the host port run here (the same Rust), the producer over the whole slot, the search, and
/// whether the board's candidates are the host's (`CANDS`).
fn front_end(audio: &[i16]) {
    use mfsk_core::engine::dsp::fft_mixed_1152_sc16::Plan1152Sc16;
    let mut planner = mfsk_core::engine::fft::default_planner_16();
    let board = planner.plan_forward(1152);
    let host = Plan1152Sc16::new();
    let mut lcg = 12345u32;
    let mut worst = 0i32;
    for case in 0..8 {
        let input: Vec<Complex<i16>> = (0..1152)
            .map(|n| {
                if case < 4 {
                    lcg = lcg.wrapping_mul(1664525).wrapping_add(1013904223);
                    Complex::new(((lcg >> 16) as i16) >> 4, 0)
                } else {
                    let ph = core::f32::consts::TAU * (case * 37) as f32 * n as f32 / 1152.0;
                    Complex::new((3000.0 * ph.cos()) as i16, if n < 576 { 0 } else { (2000.0 * ph.sin()) as i16 })
                }
            })
            .collect();
        let (mut a, mut b) = (input.clone(), input);
        board.process(&mut a);
        host.process(&mut b);
        for (x, y) in a.iter().zip(&b) {
            worst = worst.max((x.re as i32 - y.re as i32).abs()).max((x.im as i32 - y.im as i32).abs());
        }
    }
    let mut buf = vec![Complex::new(0i16, 0); 1152];
    let t0 = now_us();
    for _ in 0..20 {
        board.process(&mut buf);
    }
    let fft_us = (now_us() - t0) as f64 / 20.0;
    fft_stages();
    log::info!("ft4-cells-bench: 1152-pt sc16 FFT, board against the host port over 8 inputs: worst {worst} LSB; {fft_us:.0} us a transform");
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
    let mut producer = Ft4CellsProducer::new(audio.len(), ft4_gain_shift_for_peak(peak));
    let t0 = now_us();
    producer.finish(audio);
    let prod_us = now_us() - t0;
    // the same producer on the host port's transform: how many cells the board's FFT moves, and by how much
    let mut host_p = Ft4CellsProducer::with_fft(audio.len(), ft4_gain_shift_for_peak(peak), Box::new(HostPort(Plan1152Sc16::new())));
    host_p.finish(audio);
    let (mut moved, mut cells_n, mut worst_cell, mut hist) = (0usize, 0usize, 0i32, [0usize; 4]);
    for r in 0..producer.rows() {
        for (a, b) in producer.store().row(r).unwrap().iter().zip(host_p.store().row(r).unwrap()) {
            let d = (*a as i32 - *b as i32).abs();
            cells_n += 1;
            moved += usize::from(d != 0);
            worst_cell = worst_cell.max(d);
            hist[(d as usize).min(3)] += 1;
        }
    }
    log::info!(
        "ft4-cells-bench: cells, board FFT against the host port: {moved} of {cells_n} differ, worst {worst_cell} half-dB; |diff| 0 / 1 / 2 / 3+: {} / {} / {} / {}",
        hist[0], hist[1], hist[2], hist[3]
    );
    let t0 = now_us();
    let cands = search(producer.store(), 30);
    let search_us = now_us() - t0;
    let t0 = now_us();
    let sum = core::hint::black_box(mfsk_core::ft4::cells::score_every_position(producer.store()));
    let score_us = now_us() - t0;
    log::info!("ft4-cells-bench: the search's scoring alone (every position, no heap) {:.1} ms (sum {sum})", score_us as f64 / 1e3);
    // the same arithmetic on a copy of the store: in PSRAM (the heap's) and in internal DRAM
    {
        let st = producer.store();
        let (n, len) = (st.filled_rows(), st.row_len());
        let mut ps: Vec<u8> = Vec::with_capacity(n * len);
        for r in 0..n {
            ps.extend_from_slice(st.row(r).unwrap());
        }
        let ib: &mut [u8] = internal(n * len);
        ib.copy_from_slice(&ps);
        let t0 = now_us();
        let a = core::hint::black_box(score_replica(&ps, len, n, st.first_bin()));
        let t_ps = now_us() - t0;
        let t0 = now_us();
        let b = core::hint::black_box(score_replica(ib, len, n, st.first_bin()));
        let t_in = now_us() - t0;
        log::info!(
            "ft4-cells-bench: the scoring's replica on the store's bytes: in PSRAM {:.1} ms, in internal DRAM {:.1} ms (sums {a} {b}, the library's {sum}; {} kB at {:p} and {:p})",
            t_ps as f64 / 1e3,
            t_in as f64 / 1e3,
            n * len / 1024,
            ps.as_ptr(),
            ib.as_ptr()
        );
    }
    // the board's own candidates through the worker: does the cells' FFT difference cost a decode?
    {
        let opts = Ft4CellsOptions::p0();
        let mut w = Ft4CellsWorker::with_scratch(&opts, DftScratch::in_buffer(internal_scratch()));
        let mut got: Vec<String> = cands
            .iter()
            .filter_map(|c| w.decode_candidate(audio, c, None))
            .map(|r| mfsk_core::msg::wsjt77::unpack77(r.message77()).unwrap_or_default())
            .collect();
        got.sort();
        got.dedup();
        let mut want: Vec<&str> = CANDS.iter().map(|c| c.3).filter(|m| !m.is_empty()).collect();
        want.sort();
        let lost: Vec<&&str> = want.iter().filter(|m| !got.iter().any(|g| g == **m)).collect();
        let new: Vec<&String> = got.iter().filter(|g| !want.contains(&g.as_str())).collect();
        log::info!("ft4-cells-bench: the board's own 30 candidates decode {} messages; the host's {}; lost {lost:?}, new {new:?}", got.len(), want.len());
    }
    let same = cands
        .iter()
        .zip(CANDS.iter())
        .filter(|(c, h)| c.carrier_bin == h.0 && c.row0 == h.1 && c.score == h.2)
        .count();
    log::info!(
        "ft4-cells-bench: producer {} rows in {:.1} ms ({:.0} us a transform of two rows); search {:.1} ms; {same} of 30 candidates as the host's",
        producer.rows(),
        prod_us as f64 / 1e3,
        prod_us as f64 / (producer.rows() as f64 / 2.0),
        search_us as f64 / 1e3
    );
    for (i, c) in cands.iter().enumerate() {
        let h = CANDS[i];
        if (c.carrier_bin, c.row0, c.score) != (h.0, h.1, h.2) {
            log::info!("ft4-cells-bench: candidate {i} board ({}, {}, {}) host ({}, {}, {})", c.carrier_bin, c.row0, c.score, h.0, h.1, h.2);
        }
    }
}

fn bench() {
    mfsk_core_m5stack_cores3_app::board::log_stack_place("ft4-cells-bench");
    let audio: Vec<i16> = GOLDEN_AUDIO
        .chunks_exact(2)
        .map(|b| i16::from_le_bytes([b[0], b[1]]))
        .collect();
    let opts = Ft4CellsOptions::p0();
    front_end(&audio);
    // the DFT's memory in internal DRAM (third run: the first two had it on the heap, PSRAM, each table over the 2 kB threshold)
    let mut worker = Ft4CellsWorker::with_scratch(&opts, DftScratch::in_buffer(internal_scratch()));
    let mut dft = DftScratch::in_buffer(internal_scratch());
    let (mut t_ref, mut t_dft, mut t_all, mut worst) = (0i64, 0i64, 0i64, 0i64);
    let (mut same, mut decoded) = (0usize, 0usize);
    let mut results = Vec::new();
    for (i, &(b, r0, sc, want)) in CANDS.iter().enumerate() {
        let c = Ft4CellsCand::new(b, r0, sc);
        let t0 = now_us();
        let (s0, f, _) = dft.refine(&audio, &c);
        let t1 = now_us();
        let cs = dft.direct_cs(&audio, s0, f);
        let t2 = now_us();
        core::hint::black_box(&cs);
        let r = worker.decode_candidate(&audio, &c, None);
        let t3 = now_us();
        let got = r.as_ref().map(|r| unpack77(r.message77()).unwrap_or_default()).unwrap_or_default();
        if let Some(r) = r {
            results.push(r);
        }
        let (refine_us, dft_us, all_us) = (t1 - t0, t2 - t1, t3 - t2);
        let ladder_us = all_us - refine_us - dft_us;
        t_ref += refine_us;
        t_dft += dft_us;
        t_all += all_us;
        worst = worst.max(all_us);
        same += usize::from(got == want);
        decoded += usize::from(!got.is_empty());
        log::info!(
            "cand {i:>2}: refine {:>6.2} ms, direct_cs {:>6.2} ms, ladder {:>6.2} ms, candidate {:>6.2} ms | {} {}",
            refine_us as f64 / 1e3,
            dft_us as f64 / 1e3,
            ladder_us as f64 / 1e3,
            all_us as f64 / 1e3,
            if got == want { "same as host" } else { "DIFFERS from host" },
            if got.is_empty() { "-" } else { got.as_str() }
        );
    }
    let n = CANDS.len() as f64;
    log::info!(
        "ft4-cells-bench: 30 candidates, one core: mean refine {:.2} ms, direct_cs {:.2} ms, ladder {:.2} ms, candidate {:.2} ms (worst {:.2}); all 30 {:.0} ms; {decoded} decoded, {same} of 30 as the host",
        t_ref as f64 / n / 1e3,
        t_dft as f64 / n / 1e3,
        (t_all - t_ref - t_dft) as f64 / n / 1e3,
        t_all as f64 / n / 1e3,
        worst as f64 / 1e3,
        t_all as f64 / 1e3
    );
    let (fast, slow_align, slow_len) = embedded_shared::esp_dsp_dotprod::dotprod_path_report();
    log::info!("ft4-cells-bench: dot products on the PIE path {fast}, scalar for alignment {slow_align}, for length {slow_len}");
    // the second pass's subtraction (`mfsk_core::ft4::cells::subtract_cheap_blocks`, 4-symbol blocks) of each decode, on a copy of
    // the slot in PSRAM as the receiver's is; predicted from the code (~30 flops, 4 loads a sample, 2 x 60 480 samples): 40-50 ms
    let mut pulse = mfsk_core::ft4::cells::GfskPulse::new();
    let mut a = audio.clone();
    let mut t_sub = Vec::new();
    for r in &results {
        let t0 = now_us();
        mfsk_core::ft4::cells::subtract_cheap_blocks(&mut a, r, &mut pulse, 4);
        t_sub.push(now_us() - t0);
    }
    log::info!(
        "ft4-cells-bench: subtraction of {} decodes, ms each: {:?}; mean {:.1} ms, all {:.0} ms",
        t_sub.len(),
        t_sub.iter().map(|&t| (t / 100) as f64 / 10.0).collect::<Vec<_>>(),
        t_sub.iter().sum::<i64>() as f64 / t_sub.len().max(1) as f64 / 1e3,
        t_sub.iter().sum::<i64>() as f64 / 1e3
    );
    // the same by stage (`subtract_stage`): one pass, reference only / + the fit's sums / + the subtraction; cycles a frame sample at
    // 240 MHz. Predicted from the code: 60-80 / +15-20 / +20-30
    let nfs = 105.0 * 576.0;
    // second version (2026-11-29): the deviation from a table, the ramp in two symbols only, the range outside the loop, the cosine's
    // series second order; predicted 60-70 / 90-110 / 95-115 against the first's 99 / 163 / 170 (staging the audio in internal DRAM
    // changed nothing: 174 / 192)
    for (stage, name) in [(0u8, "reference only"), (1, "+ fit sums"), (2, "+ subtraction")] {
        let mut a = audio.clone();
        let t0 = now_us();
        let mut sink = 0.0f32;
        for r in &results {
            sink += mfsk_core::ft4::cells::subtract_stage(&mut a, r, &mut pulse, stage);
        }
        let us = (now_us() - t0) as f64 / results.len().max(1) as f64;
        core::hint::black_box(sink);
        log::info!("ft4-cells-bench: subtraction pass, {name}: {:.1} ms a station, {:.0} cycles a sample", us / 1e3, us * 240.0 / nfs);
    }
    // fixed point (`subtract_fixed_blocks`: a u32 phase, a Q15 sine table, integer sums): first version 61 / 147 / 105 cycles (i64 sums, bounds checks; predicted 10-15 / 25-35 / 25-35); i32 sums and fixed-length tables: predicted 15-20 / 30-40 / 30-40
    let mut fixed = mfsk_core::ft4::cells::FixedTables::new();
    let mut a = audio.clone();
    let t0 = now_us();
    for r in &results {
        mfsk_core::ft4::cells::subtract_fixed_blocks(&mut a, r, &mut fixed, 4);
    }
    log::info!("ft4-cells-bench: fixed subtraction: {:.1} ms a station", (now_us() - t0) as f64 / results.len().max(1) as f64 / 1e3);
    // the PIE design's scalar half alone (2026-11-29): the fit's wr, wi and the subtraction's R sin(phi + theta) written to buffers in
    // internal DRAM, a symbol at a time; the go / no-go for PIE: well over 40 cycles a sample and the slot budget is out of reach
    for (stage, name) in [
        (0u8, "reference only"),
        (1, "+ fit sums"),
        (2, "+ subtraction"),
        (3, "write wr, wi"),
        (4, "write R sin(phi + theta)"),
    ] {
        let mut a = audio.clone();
        let t0 = now_us();
        let mut sink = 0i64;
        for r in &results {
            sink += mfsk_core::ft4::cells::subtract_fixed_stage(&mut a, r, &mut fixed, stage);
        }
        let us = (now_us() - t0) as f64 / results.len().max(1) as f64;
        core::hint::black_box(sink);
        log::info!("ft4-cells-bench: fixed pass, {name}: {:.1} ms a station, {:.0} cycles a sample", us / 1e3, us * 240.0 / nfs);
    }
    // a SIMD shape (the fit's dot products by esp-dsp's `dspi_dotprod_s16_aes3`) was measured here and dropped: 51.9 ms a station
    // against 59.2 with scalar dots, the scalar half dominating, and the PIE dot wrong (21 127 168 against 28 340 875) for a reason
    // not found (FT4_CELLS_DESIGN.md section 15)
    // the DFT's memory halved (FT4_CELLS_DESIGN.md section 20, option B): a 576-sample dot product of an i16 symbol with a Q15 table,
    // against the f32 PIE one the worker uses; both in internal DRAM, 2 000 dots each. Predicted from the code (opt-level 3, scalar):
    // 5-6 cycles an element, ~14 us a dot, against ~10 us for the f32 PIE dot
    {
        let xi: &'static mut [i16] = internal::<i16>(576);
        let wi: &'static mut [i16] = internal::<i16>(576);
        let xf: &'static mut [f32] = internal::<f32>(576);
        let wf: &'static mut [f32] = internal::<f32>(576);
        for n in 0..576 {
            xi[n] = audio[30_000 + n];
            xf[n] = f32::from(audio[30_000 + n]);
            let a = (n as f32 * 0.537).cos();
            wi[n] = (a * 32_767.0) as i16;
            wf[n] = a;
        }
        const R: usize = 2_000;
        let t0 = now_us();
        let mut sf = 0.0f32;
        for _ in 0..R {
            sf += mfsk_core::engine::dsp::dotprod::dot_f32(core::hint::black_box(&xf[..]), core::hint::black_box(&wf[..]));
        }
        let t_f = (now_us() - t0) as f64 / R as f64;
        let t0 = now_us();
        let mut s9 = 0i64;
        for _ in 0..R {
            let (x, w) = (core::hint::black_box(&xi[..]), core::hint::black_box(&wi[..]));
            s9 += i64::from(x.iter().zip(w).map(|(&a, &b)| (i32::from(a) * i32::from(b)) >> 9).sum::<i32>());
        }
        let t_9 = (now_us() - t0) as f64 / R as f64;
        let t0 = now_us();
        let mut s64 = 0i64;
        for _ in 0..R {
            let (x, w) = (core::hint::black_box(&xi[..]), core::hint::black_box(&wi[..]));
            s64 += x.iter().zip(w).map(|(&a, &b)| i64::from(i32::from(a) * i32::from(b))).sum::<i64>();
        }
        let t_64 = (now_us() - t0) as f64 / R as f64;
        log::info!(
            "ft4-cells-bench: dot of 576: f32 PIE {t_f:.2} us, i16 (>>9, i32 sum) {t_9:.2} us, i16 (i64 sum) {t_64:.2} us; sums {:.0} / {} / {} (the three agree to the shift and the table's rounding)",
            sf / R as f32 * 32_767.0,
            (s9 / R as i64) << 9,
            s64 / R as i64
        );
    }
    // esp-dsp's PIE s16 dot (`dspi_dotprod_s16_aes3`) by shape: the 2026-11-29 run used 144 x 4 and got 21 127 168 for 28 340 875;
    // its PIE body steps a row 32 elements at a time, so a row length that is a multiple of 32 is tried against 144; the input (the
    // audio side, `ld.128.usar`) aligned and 2 bytes off; the filter (`vld.128`) always 16-aligned. One call at shift 0 here is exact
    // only if the sum fits 16 bits, so the inputs are scaled down to make it fit (x / 64, w / 64)
    {
        #[repr(C)]
        struct Image2d { data: *mut core::ffi::c_void, step_x: i32, step_y: i32, stride_x: i32, stride_y: i32, size_x: i32, size_y: i32 }
        unsafe extern "C" {
            fn dspi_dotprod_s16_aes3(a: *mut Image2d, b: *mut Image2d, out: *mut i16, cx: i32, cy: i32, shift: i32) -> i32;
        }
        let xbuf: &'static mut [i16] = internal::<i16>(576 + 8);
        let wbuf: &'static mut [i16] = internal::<i16>(576);
        for n in 0..576 {
            xbuf[n] = audio[30_000 + n] / 64;
            xbuf[n + 1] = xbuf[n + 1];
            wbuf[n] = (((n as f32 * 0.537).cos()) * 512.0) as i16;
        }
        for n in (0..576).rev() {
            xbuf[n + 1] = xbuf[n];
        }
        // xbuf[1..577] is the 2-bytes-off copy; xbuf[0..576] shifted back for the aligned case below
        let off: Vec<i16> = xbuf[1..577].to_vec();
        for n in 0..576 {
            xbuf[n] = off[n];
        }
        let want: i64 = xbuf[..576].iter().zip(wbuf.iter()).map(|(&a, &b)| i64::from(a) * i64::from(b)).sum();
        for &(cx, cy) in &[(144i32, 4i32), (64, 9), (96, 6), (32, 18), (192, 3)] {
            for misalign in [0usize, 1] {
                if misalign == 1 {
                    for n in (0..576).rev() {
                        xbuf[n + 1] = xbuf[n];
                    }
                }
                let xp = xbuf[misalign..].as_ptr();
                let img = |p: *const i16| Image2d { data: p as *mut _, step_x: 1, step_y: 1, stride_x: cx, stride_y: cy, size_x: cx, size_y: cy };
                let (mut a, mut b, mut out) = (img(xp), img(wbuf.as_ptr()), 0i16);
                let t0 = now_us();
                for _ in 0..1000 {
                    unsafe { dspi_dotprod_s16_aes3(&mut a, &mut b, &mut out, cx, cy, 0) };
                }
                let us = (now_us() - t0) as f64 / 1000.0;
                log::info!("ft4-cells-bench: dspi s16 {cx} x {cy}, input {}: {} against {} (the exact sum {want} to 16 bits) ({:.2} us)", if misalign == 0 { "aligned" } else { "2 B off" }, out, want as i16, us);
                if misalign == 1 {
                    for n in 0..576 {
                        xbuf[n] = xbuf[n + 1];
                    }
                }
            }
        }
    }
    // `dspi_dotprod_s16_aes3` (64 x 9) by shift, against the exact sum's `(sum + 2^(shift-1)) >> shift` (ANSI's): the Q15 DFT built
    // on it decoded nothing (2026-11-30), where shift 0 had been right
    {
        let x: &'static mut [i16] = internal::<i16>(576);
        let w: &'static mut [i16] = internal::<i16>(576);
        for n in 0..576 {
            x[n] = audio[30_000 + n];
            w[n] = (((n as f32 * 0.537).cos()) * 32_767.0) as i16;
        }
        let exact: i64 = x.iter().zip(w.iter()).map(|(&a, &b)| i64::from(a) * i64::from(b)).sum();
        let mut line = alloc_string();
        for shift in [1i32, 4, 8, 12, 15, 16, 17, 20, 24, 26, 28, 30] {
            let mut out = 0i16;
            #[repr(C)]
            struct Image2d { data: *mut core::ffi::c_void, step_x: i32, step_y: i32, stride_x: i32, stride_y: i32, size_x: i32, size_y: i32 }
            unsafe extern "C" {
                fn dspi_dotprod_s16_aes3(a: *mut Image2d, b: *mut Image2d, out: *mut i16, cx: i32, cy: i32, shift: i32) -> i32;
            }
            let img = |p: *const i16| Image2d { data: p as *mut _, step_x: 1, step_y: 1, stride_x: 64, stride_y: 9, size_x: 64, size_y: 9 };
            let (mut a, mut b) = (img(x.as_ptr()), img(w.as_ptr()));
            unsafe { dspi_dotprod_s16_aes3(&mut a, &mut b, &mut out, 64, 9, shift) };
            let want = ((exact + (1i64 << (shift - 1))) >> shift) as i16;
            line.push_str(&format!(" s{shift}: {out}/{want}"));
        }
        log::info!("ft4-cells-bench: dspi by shift (got/want), exact {exact}:{line}");
        let pie = mfsk_core::engine::dsp::dotprod::dot_i16(x, w);
        log::info!("ft4-cells-bench: dot_i16 {pie} against {exact}");
    }
    // two cores calling the PIE s16 dot at once (the receiver crashed doing so, 2026-11-30): internal stacks first, then PSRAM
    // 2026-11-30: 0 of 4 000 000 differed either way (log `ft4_cells_bench_two_core_dot_*`); off for the run time
    if false {
        two_core_dot(false);
        two_core_dot(true);
    }
    // the receiver's way of making tasks (`xTaskCreatePinnedToCoreWithCaps`, PSRAM stacks), three conditions one at a time
    for (mode, what) in [
        (0u32, "(a) a WithCaps task per core, dots only"),
        (1, "(b) the same, a 1152-point sc16 FFT (PIE) between dots in the same task"),
        (2, "(c) two WithCaps tasks on core 0 at one priority (time-sliced), dots only"),
    ] {
        log::info!("ft4-cells-bench: start {what}");
        with_caps_dot(mode);
        log::info!("ft4-cells-bench: end {what}");
    }
    log::info!("ft4-cells-bench: done");
}

static WC_DONE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static WC_BAD: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

extern "C" fn wc_task(arg: *mut core::ffi::c_void) {
    let arg = arg as usize;
    let (mode, seed) = (arg >> 8, arg & 0xff);
    let x: &'static mut [i16] = internal::<i16>(576);
    let w: &'static mut [i16] = internal::<i16>(576);
    for n in 0..576 {
        x[n] = ((((n * 7919 + seed * 104_729) % 65_521) as i32) - 32_760) as i16;
        w[n] = (((n as f32 * 0.537 + seed as f32).cos()) * 16_384.0) as i16;
    }
    let mut fft = (mode == 1).then(|| mfsk_core::engine::fft::default_planner_16().plan_forward(1152));
    let mut fbuf: Vec<num_complex::Complex<i16>> = vec![num_complex::Complex::new(0, 0); 1152];
    let first = mfsk_core::engine::dsp::dotprod::dot_i16(x, w);
    let exact = mfsk_core::engine::dsp::dotprod::dot_i16_portable(x, w);
    let mut bad = 0u32;
    for i in 0..200_000u32 {
        if mfsk_core::engine::dsp::dotprod::dot_i16(core::hint::black_box(&x[..]), core::hint::black_box(&w[..])) != first {
            bad += 1;
        }
        if let Some(f) = fft.as_mut() {
            if i % 16 == 0 {
                for (k, c) in fbuf.iter_mut().enumerate() {
                    *c = num_complex::Complex::new(x[k % 576] >> 3, 0);
                }
                f.process(&mut fbuf);
            }
        }
    }
    log::info!("ft4-cells-bench: task seed {seed}: {bad} of 200 000 differ; first {first}, exact {exact}");
    WC_BAD.fetch_add(bad, core::sync::atomic::Ordering::Relaxed);
    WC_DONE.fetch_add(1, core::sync::atomic::Ordering::Release);
    // SAFETY: a task may delete itself; its caps memory is freed by the idle task
    unsafe { esp_idf_svc::sys::vTaskDeleteWithCaps(core::ptr::null_mut()) };
}

/// Two tasks made as the receiver makes its slot task and worker (`xTaskCreatePinnedToCoreWithCaps`, 16 kB PSRAM stacks, priority 5):
/// mode 0 one per core, 1 the same with sc16 FFTs between the dots, 2 both on core 0 (one priority, time-sliced).
fn with_caps_dot(mode: u32) {
    WC_DONE.store(0, core::sync::atomic::Ordering::Release);
    for (i, core) in [(1usize, 0i32), (2, if mode == 2 { 0 } else { 1 })] {
        let ok = unsafe {
            esp_idf_svc::sys::xTaskCreatePinnedToCoreWithCaps(
                Some(wc_task),
                c"wcdot".as_ptr(),
                16 * 1024,
                ((mode as usize) << 8 | i) as *mut core::ffi::c_void,
                5,
                core::ptr::null_mut(),
                core,
                esp_idf_svc::sys::MALLOC_CAP_SPIRAM | esp_idf_svc::sys::MALLOC_CAP_8BIT,
            )
        };
        assert_eq!(ok, 1, "ft4-cells-bench: WithCaps task");
    }
    while WC_DONE.load(core::sync::atomic::Ordering::Acquire) < 2 {
        std::thread::sleep(std::time::Duration::from_millis(100));
    }
    log::info!("ft4-cells-bench: mode {mode}: {} results differ in all", WC_BAD.swap(0, core::sync::atomic::Ordering::Relaxed));
}

/// A task per core, each `dot_i16` 2 000 000 times on its own internal buffers, counting results that differ from its first (checked
/// against the portable sum).
fn two_core_dot(psram: bool) {
    use esp_idf_svc::hal::cpu::Core;
    let job = |seed: usize| {
        move || {
            let x: &'static mut [i16] = internal::<i16>(576);
            let w: &'static mut [i16] = internal::<i16>(576);
            for n in 0..576 {
                x[n] = ((((n * 7919 + seed * 104_729) % 65_521) as i32) - 32_760) as i16;
                w[n] = (((n as f32 * 0.537 + seed as f32).cos()) * 16_384.0) as i16;
            }
            let exact = mfsk_core::engine::dsp::dotprod::dot_i16_portable(x, w);
            let first = mfsk_core::engine::dsp::dotprod::dot_i16(x, w);
            let mut bad = 0usize;
            for _ in 0..2_000_000 {
                if mfsk_core::engine::dsp::dotprod::dot_i16(core::hint::black_box(&x[..]), core::hint::black_box(&w[..])) != first {
                    bad += 1;
                }
            }
            log::info!(
                "ft4-cells-bench: two cores, {} stacks: core {} task: {bad} of 2 000 000 differ from the first; first {first}, exact {exact}",
                if psram { "PSRAM" } else { "internal" },
                seed - 1
            );
        }
    };
    let spawn = |name: &'static core::ffi::CStr, core: Core, seed: usize| {
        if psram {
            mfsk_core_m5stack_cores3_app::board::spawn_named_psram(name, 16 * 1024, Some(5), Some(core), job(seed))
        } else {
            mfsk_core_m5stack_cores3_app::board::spawn_named_tuned(name, 16 * 1024, Some(5), Some(core), job(seed))
        }
    };
    let t0 = now_us();
    let a = spawn(c"dotc0", Core::Core0, 1).expect("spawn core 0");
    let b = spawn(c"dotc1", Core::Core1, 2).expect("spawn core 1");
    let (ra, rb) = (a.join(), b.join());
    log::info!(
        "ft4-cells-bench: two cores, {} stacks: both done in {} ms (joined: {}, {})",
        if psram { "PSRAM" } else { "internal" },
        (now_us() - t0) / 1000,
        ra.is_ok(),
        rb.is_ok()
    );
}

fn main() {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    // the mixed-radix FFTs' shared f32 scratch in internal DRAM, before anything plans a transform (the fourth run lacked it)
    let internal = embedded_shared::esp_dsp_fft::reserve_mixed_scratch();
    log::info!("ft4-cells-bench: mixed-radix FFT scratch in {}", if internal { "internal DRAM" } else { "PSRAM" });
    let h = mfsk_core_m5stack_cores3_app::board::spawn_named_psram(c"ft4cb", 48 * 1024, Some(5), None, bench)
        .expect("ft4-cells-bench: spawn");
    let _ = h.join();
    loop {
        std::thread::sleep(std::time::Duration::from_secs(60));
    }
}

fn alloc_string() -> String {
    String::new()
}
