//! Tier C (`#[ignore]`d): the Q65 receiver by use case (#796), against `jt9` (b14; u6: b13) through `scripts/upstream-baseline.py`
//! (tasks `q65/u1`, `u2`, `u3`, `u5`, `u6` in `scripts/upstream_tasks.json`; u4, averaging, is `q65_averaging_sweep`).
//!
//! WHY NOT ONE SIGNAL 15 TIMES. A corpus of one message at three offsets repeated per SNR says little about the next message. Every
//! file of `scripts/gen_q65_usecase_wavs.py` is its own pattern -- message (CQ, a QSO between others, the QSO's own steps), frequency
//! (80 % within the Rx window = `near`, 20 % elsewhere = `far`), DT, Doppler spread, drift, its own stations in u5, its own noise --
//! and says what it holds in `truth.tsv`, which this test and `scripts/upstream-baseline.py` both read. Both sides are given the same
//! conditions (Rx frequency, F Tol, depth, AP, EME search, Max Drift):
//!
//! | test | use | request, as `jt9` b13 is run |
//! |---|---|---|
//! | `q65_uc_u1` | Rx known, CQ / others' messages, AWGN | Rx 1500, F Tol 20, depth Fast (`-d 1`), CQ hint |
//! | `q65_uc_u2` | EME: a QSO message to the Rx station, DT 1.5-3.2 s, spread | `Decoder` with the file's calls (its AP list and passes), Deep (`-d 3 -c -x -g`) |
//! | `q65_uc_u3` | ionoscatter / rainscatter: spread | Rx 1500, F Tol 20, Normal (`-d 2`) |
//! | `q65_uc_u5` | a crowded band, the weakest station is the target | no Rx frequency (`jt9 -f 3500`), Fast |
//! | `q65_uc_u6` | drift -8..+8 Hz/min | Rx 1500, F Tol 20, `max_drift(50)`, search window 1480..1520 |
//!
//! The EME search ("Decode at 52 s") is on for a 60 s Q65 only, as `jt9`'s command line sets it (`jt9_params_init.f90`,
//! `apply_per_mode_policy`); u2 runs the oracle build that has it on for every period.
//!
//! A hit is the file's message within its `tol_hz` of its frequency; "unexpected" is any other decode that is not one of the file's
//! other stations. `MFSK_Q65_UC_SUMMARY_CSV` is the summary the baseline script reads: two rows per file (`plain`: a decode without
//! AP, `cq`: any decode). Output is a recall table; the comparison with `jt9` and the verdict are `upstream-baseline.py compare`'s.

#![cfg(all(feature = "q65", any(feature = "fft-rustfft", feature = "fft-extern")))]

use std::collections::BTreeMap;
use std::io::Write;
use std::path::PathBuf;

use mfsk_core::__internal::q65::DecodeRequest;
use mfsk_core::decoder::{DecodeParams, Decoder, QsoProgress, SlotInput};
use mfsk_core::engine::FrameLayout;
use mfsk_core::msg::ApHint;
use mfsk_core::q65::rx::GridDepth;
use mfsk_core::q65::search::default_search_params;
use mfsk_core::q65::{
    Q65a15, Q65a30, Q65a60, Q65a300, Q65b60, Q65c60, Q65d60, Q65d120, Q65e60, Q65e120,
};

#[allow(dead_code)]
mod common;
use common::corpus_truth::{self as q65_truth, Truth};
use common::{load_wav_f32_opt, parse_snr_tag};

const RX_HZ: f32 = 1500.0;
const FTOL_HZ: f32 = 20.0;
/// `max_drift` of u6, in symbol-rate bins; the same value `MFSK_ORACLE_MAX_DRIFT` gives `jt9`.
const MAX_DRIFT_BINS: u32 = 50;

#[derive(Clone, Copy, PartialEq)]
enum Task {
    U1,
    U2,
    U3,
    U5,
    U6,
}

impl Task {
    fn tag(self) -> &'static str {
        match self {
            Task::U1 => "u1",
            Task::U2 => "u2",
            Task::U3 => "u3",
            Task::U5 => "u5",
            Task::U6 => "u6",
        }
    }
    fn depth(self) -> GridDepth {
        match self {
            Task::U2 => GridDepth::Deep,
            Task::U3 => GridDepth::Normal,
            _ => GridDepth::Fast,
        }
    }
    /// u5 is the band with no Rx frequency.
    fn rx(self) -> Option<f32> {
        (self != Task::U5).then_some(RX_HZ)
    }
}

/// Per `(submode, where, snr)` cell: `(plain hits, any hits, files, unexpected)`.
type Cell = (u32, u32, u32, u32);

struct Job {
    submode: String,
    where_: String,
    snr: i32,
    file: String,
    path: PathBuf,
}

/// `(plain hit, any hit, (unexpected without AP, unexpected))` for one file.
fn decode_one(
    task: Task,
    submode: &str,
    audio: &[f32],
    t: &Truth,
    cq: &ApHint,
) -> (bool, bool, (u32, u32)) {
    macro_rules! go {
        ($p:ty) => {{
            // As `q65sim` places the frame: the search is around the nominal start.
            let nominal = (<$p as FrameLayout>::TX_START_OFFSET_S * 12_000.0) as usize;
            let mut params = default_search_params();
            if task == Task::U6 {
                // upstream's Max Drift narrows the search to nfqso +- ntol
                params.freq_min_hz = RX_HZ - FTOL_HZ;
                params.freq_max_hz = RX_HZ + FTOL_HZ;
            }
            // u2 is what `jt9 -c -x -g` reads: the decoder, which builds the AP passes and the list itself.
            if task == Task::U2 {
                let p = DecodeParams::for_band((params.freq_min_hz, params.freq_max_hz))
                    .rx_freq(RX_HZ)
                    .station(&t.my, "")
                    .qso(&t.his, &t.grid, QsoProgress::Calling)
                    .eme_delay(true);
                let mut p = p;
                p.tol_hz = Some(FTOL_HZ);
                Decoder::<$p>::new(p)
                    .decode(&SlotInput::f32(audio).period(0))
                    .rows
                    .into_iter()
                    .map(|r| r.native)
                    .collect()
            } else {
            let mut req = DecodeRequest::<$p>::new(audio, 12_000, nominal, params)
                .ap_hint(cq)
                .depth(task.depth());
            if let Some(f) = task.rx() {
                req = req.rx_freq(f).ftol(FTOL_HZ);
            }
            if task == Task::U6 {
                req = req.max_drift(
                    std::env::var("MFSK_Q65_UC_MAX_DRIFT")
                        .ok()
                        .and_then(|v| v.parse().ok())
                        .unwrap_or(MAX_DRIFT_BINS),
                );
            }
            // `jt9`'s command line turns the EME search on for a 60 s Q65 only (u2: every period, on the oracle build).
            if submode.ends_with("60") {
                req = req.eme_delay(true);
            }
            req.decode()
            }
        }};
    }
    let out = match submode {
        "a15" => go!(Q65a15),
        "a30" => go!(Q65a30),
        "a60" => go!(Q65a60),
        "b60" => go!(Q65b60),
        "c60" => go!(Q65c60),
        "d60" => go!(Q65d60),
        "e60" => go!(Q65e60),
        "d120" => go!(Q65d120),
        "e120" => go!(Q65e120),
        "a300" => go!(Q65a300),
        _ => return (false, false, (0, 0)),
    };
    let is_want = |d: &mfsk_core::q65::Q65Result| {
        d.message == t.msg && (d.freq_hz - t.freq_hz).abs() <= t.tol_hz
    };
    let known = |d: &mfsk_core::q65::Q65Result| d.message == t.msg || t.others.contains(&d.message);
    let unexpected = |ap_too: bool| {
        out.iter()
            .filter(|d| (ap_too || !d.ap) && !known(d))
            .count() as u32
    };
    (
        out.iter().any(|d| !d.ap && is_want(d)),
        out.iter().any(is_want),
        (unexpected(false), unexpected(true)),
    )
}

fn run(task: Task) {
    let sub = format!("q65_{}_sweep", task.tag());
    let dir = common::sweep_dir("MFSK_Q65_UC_DIR", &sub);
    let Ok(entries) = std::fs::read_dir(&dir) else {
        eprintln!(
            "skipping q65_uc_{}: corpus dir not found at {:?}\nRun scripts/gen_q65_usecase_wavs.py {}",
            task.tag(),
            dir,
            task.tag()
        );
        return;
    };
    if !dir.join("truth.tsv").exists() {
        // a clean checkout has the directory (its .gitignore) and no corpus
        eprintln!("skipping q65_uc_{}: no truth.tsv in {dir:?}", task.tag());
        return;
    }
    let truth = q65_truth::load(&dir);
    let prefix = format!("q65_{}_", task.tag());
    let mut jobs = Vec::new();
    for e in entries.flatten() {
        let path = e.path();
        let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(rest) = stem.strip_prefix(&prefix) else {
            continue;
        };
        // <submode>[_<near|far|lo|hi>]_<snr tag>_<NN>
        let t: Vec<&str> = rest.split('_').collect();
        if t.len() < 3 {
            continue;
        }
        let Some(snr) = parse_snr_tag(t[t.len() - 2]) else {
            continue;
        };
        jobs.push(Job {
            submode: t[0].to_string(),
            where_: if t.len() > 3 {
                t[1].to_string()
            } else {
                String::new()
            },
            snr,
            file: stem.to_string(),
            path,
        });
    }
    if jobs.is_empty() {
        eprintln!("skipping q65_uc_{}: no files in {:?}", task.tag(), dir);
        return;
    }

    let cq = ApHint::new().with_call1("CQ");
    #[cfg(feature = "parallel")]
    use rayon::prelude::*;
    #[cfg(feature = "parallel")]
    let it = jobs.par_iter();
    #[cfg(not(feature = "parallel"))]
    let it = jobs.iter();
    let results: Vec<_> = it
        .filter_map(|j| {
            let audio = load_wav_f32_opt(&j.path)?;
            let t = truth.get(&j.file)?;
            let (plain, any, extra) = decode_one(task, &j.submode, &audio, t, &cq);
            Some((j, plain, any, extra))
        })
        .collect();

    let has_where = task != Task::U5;
    let header = if has_where {
        "submode,where,mode,snr_db,trial,pass,extra"
    } else {
        "submode,mode,snr_db,trial,pass,extra"
    };
    if let Some(mut f) = common::sweep_csv_writer("MFSK_Q65_UC_SUMMARY_CSV", header) {
        for (j, plain, any, extra) in &results {
            let trial: u32 = j.file.rsplit('_').next().unwrap().parse().unwrap();
            let g = if has_where {
                format!("{},{}", j.submode, j.where_)
            } else {
                j.submode.clone()
            };
            writeln!(
                f,
                "{g},plain,{},{trial},{},{}",
                j.snr, *plain as u8, extra.0
            )
            .unwrap();
            writeln!(f, "{g},cq,{},{trial},{},{}", j.snr, *any as u8, extra.1).unwrap();
        }
    }

    let mut cells: BTreeMap<(String, String, i32), Cell> = BTreeMap::new();
    for (j, plain, any, extra) in &results {
        let c = cells
            .entry((j.submode.clone(), j.where_.clone(), j.snr))
            .or_default();
        c.0 += *plain as u32;
        c.1 += *any as u32;
        c.2 += 1;
        c.3 += extra.1;
    }
    println!("Q65 use case {} — {:?}", task.tag(), dir);
    println!(
        "unexpected decodes: {}",
        cells.values().map(|c| c.3).sum::<u32>()
    );
    let mut last = (String::new(), String::new());
    for ((sm, wh, snr), (plain, any, n, _)) in &cells {
        if (sm.clone(), wh.clone()) != last {
            println!(
                "\n-- Q65-{sm} {wh} --\n{:>6}  {:>10}  {:>10}",
                "SNR", "plain", "any"
            );
            last = (sm.clone(), wh.clone());
        }
        println!(
            "{snr:>+5}dB  {:>10}  {:>10}",
            format!("{plain}/{n}"),
            format!("{any}/{n}")
        );
    }
}

#[test]
#[ignore]
fn q65_uc_u1() {
    run(Task::U1);
}

#[test]
#[ignore]
fn q65_uc_u2() {
    run(Task::U2);
}

#[test]
#[ignore]
fn q65_uc_u3() {
    run(Task::U3);
}

#[test]
#[ignore]
fn q65_uc_u5() {
    run(Task::U5);
}

#[test]
#[ignore]
fn q65_uc_u6() {
    run(Task::U6);
}
