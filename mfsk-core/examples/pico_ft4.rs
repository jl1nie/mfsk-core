// SPDX-License-Identifier: GPL-3.0-only
//! The Pico 2 W's FT4 receiver modelled on the host, before it is written for the board (`embedded-poc/rp2350-wifi`): FT4's cells flow at 8 kHz as the board will
//! run it, its memory counted.
//!
//! ```text
//! cargo run --release -p mfsk-core --features full,cells-flow,internal-testing --example pico_ft4 -- [--truth manifest.tsv] slot.wav...
//! ```
//!
//! Each slot (12 kHz WAV, taken to 8 kHz with `resample_to_8k`) is fed as the board gets it, 256 samples at a time: into one slot buffer made once
//! (7.5 s, 120 KB), the producer's rows (`Ft4CellsProducer::advance`) and the SNR periodogram (`Ft4SavgBuilder`) on the way; at the slot's end the rows
//! finished, the search, and every candidate through one worker reading the buffer (`Ft4Audio`). The buffer, the producer, the periodogram and the
//! worker are made once and reused, as a board keeps its large blocks (the Pico's FT8 lesson: what is made and freed each slot fragments the heap).
//!
//! stdout per slot: `S <name> model <n> library <n> [truth <hits>/<n>] peak <KB> (capture <KB>, search <KB>, decode <KB>)`, a `D` line per decode, and
//! `T` totals. **Fails** (exit 1) if a slot's decodes differ from `ft4::cells::decode_slot_at(.., Hz8000, p0_for)`'s.
//!
//! The library's call reads a slot as long as its file; this model, as the board, a slot of `--close` samples, the missing ones as zero (the `ft4_mult` WAVs
//! are 6.048 s, under the 6.775 s close): the store's extra rows of zeros can swap two candidates at the cut. At 30 candidates no slot of the 250 differs;
//! at 20, one (`ft4_mult_n30_049`: the library's 20th candidate was its 21st, `AG1T K7VZ RR73` decoded by the library only).
use std::alloc::{GlobalAlloc, Layout, System};
use std::collections::BTreeSet;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::engine::ft4_coarse::{Ft4SavgBuilder, Ft4SnrProfile};
use mfsk_core::ft4::cells::{
    Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, Ft4Rate, decode_slot_at,
    ft4_gain_shift_for_peak, search,
};
use mfsk_core::msg::wsjt77::unpack77;

struct Counting;
static LIVE: AtomicUsize = AtomicUsize::new(0);
static PEAK: AtomicUsize = AtomicUsize::new(0);
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let p = unsafe { System.alloc(l) };
        if !p.is_null() {
            let n = LIVE.fetch_add(l.size(), Relaxed) + l.size();
            PEAK.fetch_max(n, Relaxed);
        }
        p
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) };
        LIVE.fetch_sub(l.size(), Relaxed);
    }
}
#[global_allocator]
static A: Counting = Counting;

/// The phase's peak so far (KB), and a new phase begun from what is live now.
fn phase() -> usize {
    let p = PEAK.swap(LIVE.load(Relaxed), Relaxed);
    p / 1024
}

const RATE: Ft4Rate = Ft4Rate::Hz8000;
/// 7.5 s at 8 kHz.
const SLOT: usize = 60_000;
const BLOCK: usize = 256;

fn wav_12k(path: &str) -> Vec<i16> {
    let b = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    assert!(
        &b[..4] == b"RIFF" && u32::from_le_bytes(b[24..28].try_into().unwrap()) == 12_000,
        "{path}: a 12 kHz WAV"
    );
    let data = b.windows(4).position(|w| w == b"data").expect("data chunk") + 8;
    b[data..]
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| i16::from_le_bytes(*c))
        .collect()
}

fn text(info: &[u8]) -> String {
    unpack77(info)
        .map(|m| m.split_whitespace().collect::<Vec<_>>().join(" "))
        .unwrap_or_default()
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    // `--close N`: the capture closes after N samples (the CoreS3 closes at 6.775 s, 54 200 at 8 kHz, so its decode starts 0.7 s before the slot's end)
    let close = match args.iter().position(|a| a == "--close") {
        Some(i) => {
            let n: usize = args[i + 1].parse().expect("--close SAMPLES");
            args.drain(i..i + 2);
            n
        }
        None => SLOT,
    };
    // `--bench OUT`: the slots' 8 kHz audio (60 000 samples each, the 7.5 s slot) as the Pico's FT4 bench file (`rp2350-wifi` `BENCH=OUT PROTO=ft4`): `b"BNC4"`,
    // u32 slots, i64 UTC of the first slot in ms (12:00:00.0), the samples
    let bench = match args.iter().position(|a| a == "--bench") {
        Some(i) => {
            let o = args[i + 1].clone();
            args.drain(i..i + 2);
            Some(o)
        }
        None => None,
    };
    let mut bench_audio: Vec<i16> = Vec::new();
    let mut opts = Ft4CellsOptions::p0_for(RATE);
    // `--max-cand N`: fewer candidates than the preset's 30 (the board's time against its budget)
    if let Some(i) = args.iter().position(|a| a == "--max-cand") {
        opts.max_cand = args[i + 1].parse().expect("--max-cand N");
        args.drain(i..i + 2);
    }
    let (truth, files): (Option<String>, Vec<String>) =
        match args.iter().position(|a| a == "--truth") {
            Some(i) => (
                Some(args[i + 1].clone()),
                args.iter()
                    .enumerate()
                    .filter(|(j, _)| *j != i && *j != i + 1)
                    .map(|(_, a)| a.clone())
                    .collect(),
            ),
            None => (None, args),
        };
    let truth: Vec<(String, String)> = truth
        .map(|t| {
            std::fs::read_to_string(t)
                .unwrap()
                .lines()
                .skip(1)
                .filter_map(|l| {
                    let f: Vec<&str> = l.split('\t').collect();
                    (f.len() >= 5).then(|| {
                        (
                            f[0].to_string(),
                            f[4].split_whitespace().collect::<Vec<_>>().join(" "),
                        )
                    })
                })
                .collect()
        })
        .unwrap_or_default();
    let _ = phase();
    // made once, as the board does
    let l0 = LIVE.load(Relaxed);
    let mut buf: Vec<i16> = Vec::with_capacity(close);
    let l1 = LIVE.load(Relaxed);
    let mut producer = Ft4CellsProducer::new_at(RATE, close, 0);
    let l2 = LIVE.load(Relaxed);
    let mut worker = Ft4CellsWorker::new(&opts);
    let l3 = LIVE.load(Relaxed);
    let made = (l3 - l0) / 1024;
    println!(
        "made once: the slot buffer {} KB, the producer {} KB, the worker {} KB",
        (l1 - l0) / 1024,
        (l2 - l1) / 1024,
        (l3 - l2) / 1024
    );
    let (mut n_model, mut n_hits, mut n_truth, mut bad) = (0usize, 0usize, 0usize, 0usize);
    let mut peaks = Vec::new();
    for path in &files {
        let audio = resample_to_8k(&wav_12k(path), 12_000);
        if bench.is_some() {
            let mut a = audio.clone();
            a.resize(SLOT, 0);
            bench_audio.extend_from_slice(&a);
        }
        let audio = &audio[..audio.len().min(close)];
        let name = path.rsplit('/').next().unwrap();
        // the board knows the peak from its level (the IC-705's PCM: full scale); here the slot's own, as `decode_slot_at` does
        let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
        // the host's copy of the input is not the board's memory: left out of the phases
        let input = LIVE.load(Relaxed) / 1024 - made;
        let _ = phase();
        buf.clear();
        producer.restart(ft4_gain_shift_for_peak(peak));
        let mut savg = Ft4SavgBuilder::with_nsps(RATE.nsps(), audio.len());
        for block in audio.chunks(BLOCK) {
            buf.extend_from_slice(block);
            producer.advance(&buf, buf.len());
            savg.push(block);
        }
        let p_capture = phase() - input;
        producer.finish(&buf);
        let cands = search(producer.store(), opts.max_cand);
        let snr = Ft4SnrProfile::new(&savg.finish(), 100.0, 3_000.0);
        let p_search = phase() - input;
        let mut got: Vec<(Box<[u8]>, f32, f32, f32)> = Vec::new();
        let mut slot: &[i16] = &buf;
        for c in &cands {
            if let Some(r) = worker.decode_candidate_from(&mut slot, c, snr.as_ref())
                && !got.iter().any(|g| g.0 == r.info)
            {
                got.push((r.info.clone(), r.snr_db, r.dt_sec, r.freq_hz));
            }
        }
        drop(cands);
        let p_decode = phase() - input;
        let peak_kb = p_capture.max(p_search).max(p_decode);
        peaks.push(peak_kb);
        let lib: BTreeSet<String> = decode_slot_at(audio, RATE, &opts)
            .iter()
            .map(|r| text(&r.info))
            .collect();
        let model: BTreeSet<String> = got.iter().map(|g| text(&g.0)).collect();
        if model != lib {
            bad += 1;
        }
        let want: BTreeSet<&str> = truth
            .iter()
            .filter(|(w, _)| w == name)
            .map(|(_, m)| m.as_str())
            .collect();
        let hits = model.iter().filter(|m| want.contains(m.as_str())).count();
        n_model += model.len();
        n_hits += hits;
        n_truth += want.len();
        println!(
            "S {name} model {} library {}{} peak {peak_kb} KB (capture {p_capture}, search {p_search}, decode {p_decode}){}",
            model.len(),
            lib.len(),
            if want.is_empty() {
                String::new()
            } else {
                format!(" truth {hits}/{}", want.len())
            },
            if model != lib { "  DIFFERS" } else { "" }
        );
        for (info, snr, dt, f) in &got {
            println!("D {name} {snr:+.0} {dt:+.2} {f:.0} {}", text(info));
        }
    }
    if let Some(o) = &bench {
        let mut b = Vec::with_capacity(16 + 2 * bench_audio.len());
        b.extend_from_slice(b"BNC4");
        b.extend_from_slice(&(files.len() as u32).to_le_bytes());
        b.extend_from_slice(&43_200_000i64.to_le_bytes());
        for v in &bench_audio {
            b.extend_from_slice(&v.to_le_bytes());
        }
        std::fs::write(o, b).expect("--bench OUT");
        println!("bench file {o}: {} slots", files.len());
    }
    peaks.sort_unstable();
    println!(
        "T slots {} decodes {n_model} truth {n_hits}/{n_truth} made-once {made} KB, peak median {} KB max {} KB; slots differing from the library {bad}",
        files.len(),
        peaks.get(peaks.len() / 2).copied().unwrap_or(0),
        peaks.last().copied().unwrap_or(0)
    );
    if bad > 0 {
        std::process::exit(1);
    }
}
