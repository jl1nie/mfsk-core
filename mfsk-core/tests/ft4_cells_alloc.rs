//! Does the FT4 cells flow keep memory from one slot to the next? A counting global allocator around `decode_slot` and the worker,
//! repeated on the WSJT-X sample: the bytes still held after each repetition must not grow (a board run lost ~0.24 kB of internal
//! DRAM a slot, `FT4_CELLS_DESIGN.md` section 14). Its own test binary: the allocator is the whole process's.
#![cfg(all(feature = "ft4", feature = "ft8", feature = "fixed-point"))]

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, AtomicUsize, Ordering};

struct Counting;
static LIVE: AtomicIsize = AtomicIsize::new(0);
static BLOCKS: AtomicIsize = AtomicIsize::new(0);
static SMALL: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        LIVE.fetch_add(l.size() as isize, Ordering::Relaxed);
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

#[allow(dead_code)]
mod common;

#[test]
fn ft4_cells_decode_keeps_nothing_between_slots() {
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
