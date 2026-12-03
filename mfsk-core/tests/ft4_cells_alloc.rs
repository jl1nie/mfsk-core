//! Does the FT4 cells flow keep memory from one slot to the next? A counting global allocator around `decode_slot` and the worker,
//! repeated on the WSJT-X sample: the bytes still held after each repetition must not grow (a board run lost ~0.24 kB of internal
//! DRAM a slot, `FT4_CELLS_DESIGN.md` section 14). Its own test binary: the allocator is the whole process's.
#![cfg(all(feature = "ft4", feature = "ft8", feature = "cells-flow"))]

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, AtomicUsize, Ordering};

struct Counting;
static LIVE: AtomicIsize = AtomicIsize::new(0);
static BLOCKS: AtomicIsize = AtomicIsize::new(0);
static SMALL: AtomicUsize = AtomicUsize::new(0);
/// The high-water mark of `LIVE` (reset by a test that reads it).
static PEAK: AtomicIsize = AtomicIsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let now = LIVE.fetch_add(l.size() as isize, Ordering::Relaxed) + l.size() as isize;
        PEAK.fetch_max(now, Ordering::Relaxed);
        BLOCKS.fetch_add(1, Ordering::Relaxed);
        if l.size() <= 256 {
            SMALL.fetch_add(1, Ordering::Relaxed);
        }
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        LIVE.fetch_sub(l.size() as isize, Ordering::Relaxed);
        BLOCKS.fetch_sub(1, Ordering::Relaxed);
        unsafe { System.dealloc(p, l) }
    }
}

#[global_allocator]
static A: Counting = Counting;

/// The counters are the process's: a test measured while another runs in parallel reads that one's blocks too (the two-thread test
/// failed so, its live bytes swinging +/- 60 kB slot to slot, 2026-11-30). Every test here holds this.
static SERIAL: std::sync::Mutex<()> = std::sync::Mutex::new(());

#[allow(dead_code)]
mod common;

#[test]
fn ft4_cells_decode_keeps_nothing_between_slots() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    use mfsk_core::ft4::cells::{
        Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, ft4_gain_shift_for_peak, search,
        snr_profile,
    };
    use mfsk_core::msg::wsjt77::unpack77;
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let opts = Ft4CellsOptions::p0();
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap();
    // as the board does: one producer and one worker for the program, the slot's pieces made and dropped each slot
    let mut producer = Ft4CellsProducer::new(audio.len(), ft4_gain_shift_for_peak(peak));
    let mut worker = Ft4CellsWorker::new(&opts);
    // its capacity first: a Vec that grows here would be counted as the decoder's
    let mut held = Vec::with_capacity(40);
    for rep in 0..40 {
        producer.restart(ft4_gain_shift_for_peak(peak));
        producer.finish(&audio);
        let cands = search(producer.store(), opts.max_cand);
        let snr = snr_profile(&audio);
        let texts: Vec<String> = cands
            .iter()
            .filter_map(|c| worker.decode_candidate(&audio, c, snr.as_ref()))
            .map(|r| unpack77(r.message77()).unwrap_or_default())
            .collect();
        assert!(texts.len() >= 12, "rep {rep}: {} decodes", texts.len());
        drop((cands, snr, texts));
        held.push((LIVE.load(Ordering::Relaxed), BLOCKS.load(Ordering::Relaxed)));
    }
    eprintln!("live bytes / blocks after each repetition: {held:?}");
    let (first, last) = (held[4], held[held.len() - 1]);
    assert!(
        last.0 <= first.0 && last.1 <= first.1,
        "held grows from {first:?} after rep 4 to {last:?} after rep 39"
    );
}

/// Which stage holds it: the producer + search alone, + the SNR profile, + the worker, + `unpack77`, each 40 times, the bytes held
/// after each run of a stage printed.
#[test]
#[ignore = "diagnostic: run with --ignored --nocapture"]
fn ft4_cells_which_stage_grows() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    use mfsk_core::ft4::cells::{
        Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, ft4_gain_shift_for_peak, search,
        snr_profile,
    };
    use mfsk_core::msg::wsjt77::unpack77;
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let opts = Ft4CellsOptions::p0();
    let shift = ft4_gain_shift_for_peak(audio.iter().map(|&v| (v as i32).abs()).max().unwrap());
    let mut producer = Ft4CellsProducer::new(audio.len(), shift);
    let mut worker = Ft4CellsWorker::new(&opts);
    producer.finish(&audio);
    let cands = search(producer.store(), opts.max_cand);
    let snr = snr_profile(&audio);
    let decoded: Vec<_> = cands
        .iter()
        .filter_map(|c| worker.decode_candidate(&audio, c, snr.as_ref()))
        .collect();
    let stage = |name: &str, f: &mut dyn FnMut()| {
        let t0 = LIVE.load(Ordering::Relaxed);
        for _ in 0..40 {
            f();
        }
        eprintln!(
            "{name:<24} held +{} B over 40 runs",
            LIVE.load(Ordering::Relaxed) - t0
        );
    };
    stage("producer + search", &mut || {
        producer.restart(shift);
        producer.finish(&audio);
        drop(search(producer.store(), opts.max_cand));
    });
    stage("snr profile", &mut || drop(snr_profile(&audio)));
    stage("worker decode", &mut || {
        for c in &cands {
            drop(worker.decode_candidate(&audio, c, snr.as_ref()));
        }
    });
    stage("unpack77", &mut || {
        for r in &decoded {
            drop(unpack77(r.message77()));
        }
    });
}

/// The board's arrangement (`embedded-shared::apps::ft4_rx::decode_slot_cells`): two threads take candidates from one cursor, each
/// with its own worker kept across slots, the results made on whichever thread decoded them and dropped on the main one. The bytes
/// held after each slot must not grow. Fails if decoding on two threads at once, or freeing on another thread what one made, keeps
/// memory that one thread does not (the board lost internal DRAM a slot on this path and not on the one-thread host test).
#[test]
fn ft4_cells_two_threads_keep_nothing_between_slots() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    use mfsk_core::engine::frame::DecodeResult;
    use mfsk_core::ft4::cells::{
        Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, ft4_gain_shift_for_peak, search,
        snr_profile,
    };
    use std::sync::{Arc, Mutex};
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let audio = Arc::new(audio);
    let opts = Ft4CellsOptions::p0();
    let shift = ft4_gain_shift_for_peak(audio.iter().map(|&v| (v as i32).abs()).max().unwrap());
    let mut producer = Ft4CellsProducer::new(audio.len(), shift);
    // the two workers, kept for the program as the board keeps its two DFT memories and its core-1 task
    let w0 = Arc::new(Mutex::new(Ft4CellsWorker::new(&opts)));
    let w1 = Arc::new(Mutex::new(Ft4CellsWorker::new(&opts)));
    let mut held = Vec::with_capacity(40);
    for _ in 0..40 {
        producer.restart(shift);
        producer.finish(&audio);
        let cands = Arc::new(search(producer.store(), opts.max_cand));
        let snr = Arc::new(snr_profile(&audio));
        let next = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let res: Arc<Mutex<Vec<Option<DecodeResult>>>> =
            Arc::new(Mutex::new((0..cands.len()).map(|_| None).collect()));
        let run = |w: Arc<Mutex<Ft4CellsWorker>>| {
            let (audio, cands, snr, next, res) = (
                audio.clone(),
                cands.clone(),
                snr.clone(),
                next.clone(),
                res.clone(),
            );
            move || {
                let mut w = w.lock().unwrap();
                loop {
                    let i = next.fetch_add(1, Ordering::AcqRel);
                    if i >= cands.len() {
                        break;
                    }
                    let d = w.decode_candidate(&audio, &cands[i], (*snr).as_ref());
                    res.lock().unwrap()[i] = d;
                }
            }
        };
        let t1 = std::thread::spawn(run(w1.clone()));
        run(w0.clone())();
        t1.join().unwrap();
        let decoded = res.lock().unwrap().iter().filter(|r| r.is_some()).count();
        assert!(decoded >= 12, "{decoded} decodes");
        drop((cands, snr, next, res));
        held.push((LIVE.load(Ordering::Relaxed), BLOCKS.load(Ordering::Relaxed)));
    }
    eprintln!(
        "two threads, live bytes / blocks after each slot (from slot 5): {:?}",
        &held[4..]
    );
    let (first, last) = (held[4], held[held.len() - 1]);
    assert!(
        last.0 <= first.0 && last.1 <= first.1,
        "held grows from {first:?} after slot 5 to {last:?} after slot 40"
    );
}

/// `embedded-shared::apps::ft4_rx::cells_flow` as the board runs it, its FreeRTOS calls replaced by `std` (the worker a thread made
/// once and woken by a channel, as the task is by a notification): a `Shared` of raw pointers, the results in `UnsafeCell`s written by
/// whichever thread took the index, `JOB` an `AtomicPtr`, `done` an `AtomicBool`. On the board this path kept a few of the BP's
/// 91-byte information blocks every slot (alloc-probe backtraces, 2026-11-29); here the bytes held after each slot must not grow.
#[test]
fn ft4_cells_board_arrangement_keeps_nothing() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    use mfsk_core::engine::frame::DecodeResult;
    use mfsk_core::ft4::cells::{
        Ft4CellsCand, Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, ft4_gain_shift_for_peak,
        search, snr_profile,
    };
    use std::cell::UnsafeCell;
    use std::sync::atomic::{AtomicBool, AtomicPtr};
    struct Shared {
        audio: *const i16,
        audio_len: usize,
        cands: *const Ft4CellsCand,
        n: usize,
        next: AtomicUsize,
        res: *const UnsafeCell<Option<DecodeResult>>,
        done: AtomicBool,
    }
    unsafe impl Sync for Shared {}
    static JOB: AtomicPtr<Shared> = AtomicPtr::new(std::ptr::null_mut());
    fn run(s: &Shared, w: &mut Ft4CellsWorker) {
        let audio = unsafe { std::slice::from_raw_parts(s.audio, s.audio_len) };
        let cands = unsafe { std::slice::from_raw_parts(s.cands, s.n) };
        loop {
            let i = s.next.fetch_add(1, Ordering::AcqRel);
            if i >= cands.len() {
                break;
            }
            let d = w.decode_candidate(audio, &cands[i], None);
            unsafe { *(*s.res.add(i)).get() = d };
        }
    }
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 81_300];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    let opts = Ft4CellsOptions::p0();
    let shift = ft4_gain_shift_for_peak(audio.iter().map(|&v| (v as i32).abs()).max().unwrap());
    let mut producer = Ft4CellsProducer::new(audio.len(), shift);
    let (wake_tx, wake_rx) = std::sync::mpsc::channel::<()>();
    let worker = std::thread::spawn(move || {
        let mut w = Ft4CellsWorker::new(&Ft4CellsOptions::p0());
        while wake_rx.recv().is_ok() {
            let job = JOB.load(Ordering::Acquire);
            if job.is_null() {
                continue;
            }
            let s: &Shared = unsafe { &*job };
            run(s, &mut w);
            s.done.store(true, Ordering::Release);
        }
    });
    let mut w0 = Ft4CellsWorker::new(&opts);
    let mut held = Vec::with_capacity(60);
    for _ in 0..60 {
        producer.restart(shift);
        producer.finish(&audio);
        let cands = search(producer.store(), opts.max_cand);
        let _snr = snr_profile(&audio);
        let res: Vec<UnsafeCell<Option<DecodeResult>>> =
            (0..cands.len()).map(|_| UnsafeCell::new(None)).collect();
        let shared = Shared {
            audio: audio.as_ptr(),
            audio_len: audio.len(),
            cands: cands.as_ptr(),
            n: cands.len(),
            next: AtomicUsize::new(0),
            res: res.as_ptr(),
            done: AtomicBool::new(false),
        };
        JOB.store(&shared as *const Shared as *mut Shared, Ordering::Release);
        wake_tx.send(()).unwrap();
        run(&shared, &mut w0);
        while !shared.done.load(Ordering::Acquire) {
            std::thread::yield_now();
        }
        JOB.store(std::ptr::null_mut(), Ordering::Release);
        let decoded = res
            .iter()
            .filter(|c| unsafe { &*c.get() }.is_some())
            .count();
        assert!(decoded >= 12, "{decoded} decodes");
        drop((res, cands));
        held.push((LIVE.load(Ordering::Relaxed), BLOCKS.load(Ordering::Relaxed)));
    }
    drop(wake_tx);
    worker.join().unwrap();
    eprintln!(
        "board arrangement, held after each slot (from slot 5): {:?}",
        &held[4..12]
    );
    let (first, last) = (held[4], held[held.len() - 1]);
    assert!(
        last.0 <= first.0 && last.1 <= first.1,
        "held grows from {first:?} after slot 5 to {last:?} after slot 60"
    );
}

/// The FT4 cells flow at 8 kHz as a receiver with the slot outside its memory runs it (ICAP's radios, `docs/notes/ICAP_FIT.md`): the
/// audio arrives in blocks of 100 ms and goes to the producer and the SNR periodogram as it comes, the search runs on the store, and
/// each candidate reads its symbols through `Ft4Audio` from the slot the host keeps. The decoder's heap peak over the slot, the host's
/// copy of the audio not counted, must stay under [`PEAK_8K`]. Fails if the decoder starts holding the slot (97 kB at 8 kHz) or a
/// second store, or a buffer sized for the slot appears.
#[test]
fn ft4_cells_8k_streamed_heap_peak() {
    let _serial = SERIAL.lock().unwrap_or_else(|e| e.into_inner());
    use mfsk_core::engine::dsp::resample::resample_to_8k;
    use mfsk_core::engine::ft4_coarse::{Ft4SavgBuilder, Ft4SnrProfile};
    use mfsk_core::ft4::cells::{
        Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, Ft4Rate, ft4_gain_shift_for_peak, search,
    };
    /// Measured 2026-12-03 on the host: 165 098 B (161 kB; 153 kB at the end of the capture: the store of 86 kB for a 7.5 s slot, the
    /// producer's and the periodogram's transforms with rustfft's plans, which a board's planner makes smaller), with 10 % over it.
    const PEAK_8K: isize = 181_600;
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut a12 = vec![0i16; 90_000];
    let n = raw.len().min(a12.len());
    a12[..n].copy_from_slice(&raw[..n]);
    // the host's slot: 7.5 s at 8 kHz, made before the count starts
    let slot = resample_to_8k(&a12, 12_000);
    drop(a12);
    let rate = Ft4Rate::Hz8000;
    let opts = Ft4CellsOptions::p0_for(rate);
    let shift = ft4_gain_shift_for_peak(slot.iter().map(|&v| (v as i32).abs()).max().unwrap());
    let base = LIVE.load(Ordering::Relaxed);
    PEAK.store(base, Ordering::Relaxed);
    let mut producer = Ft4CellsProducer::new_at(rate, slot.len(), shift);
    let mut savg = Ft4SavgBuilder::with_nsps(rate.nsps(), slot.len());
    let mut have = 0;
    while have < slot.len() {
        let next = (have + 800).min(slot.len());
        savg.push(&slot[have..next]);
        producer.advance(&slot, next);
        have = next;
    }
    producer.finish(&slot);
    let after_capture = PEAK.load(Ordering::Relaxed) - base;
    let snr = Ft4SnrProfile::new(&savg.finish(), 100.0, 3000.0);
    let cands = search(producer.store(), opts.max_cand);
    let mut worker = Ft4CellsWorker::new(&opts);
    let mut decodes = 0;
    let mut src: &[i16] = &slot;
    for c in &cands {
        decodes += worker
            .decode_candidate_from(&mut src, c, snr.as_ref())
            .is_some() as usize;
    }
    let peak = PEAK.load(Ordering::Relaxed) - base;
    eprintln!(
        "FT4 cells at 8 kHz, streamed: {decodes} decodes, heap peak {peak} B ({} kB; after the capture {} kB), store {} kB",
        peak / 1024,
        after_capture / 1024,
        producer.store().n_time() * producer.store().row_len() / 1024
    );
    assert!(decodes >= 10, "{decodes} decodes");
    assert!(peak <= PEAK_8K, "heap peak {peak} B, ceiling {PEAK_8K}");
}
