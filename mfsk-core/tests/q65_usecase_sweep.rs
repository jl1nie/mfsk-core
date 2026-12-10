//! Tier C (`#[ignore]`d): the Q65 receiver by use case (#796), against `jt9` b13 through `scripts/upstream-baseline.py`
//! (tasks `q65/u1`, `u2`, `u3`, `u5` in `scripts/upstream_tasks.json`).
//!
//! WHY NOT `q65_sim_sweep` ALONE. That sweep is one station, always `CQ JL1NIE PM95`, always on the Rx frequency to the
//! hertz, always DT 0, always AWGN or one spread: one use. Q65 is used for EME (an echo 2.5 s late, a QSO message,
//! Doppler spread), for ionoscatter and rainscatter (spread, CQ), and by a skimmer that listens to a band with no Rx
//! frequency. Each is a task here, both sides given the same conditions (Rx frequency, F Tol, depth, AP, EME delay):
//!
//! | test | corpus (`scripts/gen_q65_usecase_wavs.sh`) | request, as `jt9` b13 is run |
//! |---|---|---|
//! | `q65_uc_u1` | `q65_u1_sweep`: CQ, AWGN, off the Rx frequency by -13 / 0 / +7 Hz | Rx 1500, F Tol 20, depth Fast (`-d 1`), CQ hint, `eme_delay` at 60 s (what `jt9`'s command line does) |
//! | `q65_uc_u2` | `q65_u2_sweep`: `K1ABC JA1ABC -15`, DT 2.5 s, spread | + the QSO's AP list, `eme_delay`, Deep (`-d 3 -c -x -g`) |
//! | `q65_uc_u3` | `q65_u3_sweep`: CQ, spread (A30, C60, D60) | Rx 1500, F Tol 20, Normal (`-d 2`), CQ hint |
//! | `q65_uc_u5` | `q65_u5_sweep`: 3-6 stations in one file | no Rx frequency (`jt9 -f 3500`, away from every station), Fast |
//!
//! A trial's signal sits at `1500 + delta`, `delta = -13, 0, +7` for the first, second, third third of a cell's trials
//! (`gen_q65_usecase_wavs.sh`). A hit is the expected message within 4 Hz of that frequency (u5: every station's
//! message); "unexpected" is any other decode. `MFSK_Q65_UC_SUMMARY_CSV` is the summary the baseline script reads:
//! two rows per trial (`plain`: a decode without AP, `cq`: any decode), as `q65_sim_sweep`'s.
//!
//! Output is a recall table; the comparison with `jt9` and the verdict are `scripts/upstream-baseline.py compare`'s.

#![cfg(all(feature = "q65", any(feature = "fft-rustfft", feature = "fft-extern")))]

use std::collections::BTreeMap;
use std::io::Write;
use std::path::PathBuf;

use mfsk_core::__internal::q65::DecodeRequest;
use mfsk_core::engine::FrameLayout;
use mfsk_core::msg::ApHint;
use mfsk_core::q65::rx::GridDepth;
use mfsk_core::q65::search::default_search_params;
use mfsk_core::q65::{
    Q65a15, Q65a30, Q65a60, Q65a300, Q65b60, Q65c60, Q65d60, Q65d120, Q65e60, Q65e120,
    standard_qso_codewords,
};

#[allow(dead_code)]
mod common;
use common::{load_wav_f32_opt, parse_snr_tag};

const RX_HZ: f32 = 1500.0;
const FTOL_HZ: f32 = 20.0;
/// How far a decode may be from the signal's frequency and still be the signal.
const HIT_TOL_HZ: f32 = 4.0;
/// `gen_q65_usecase_wavs.sh`: the signal's offset from the Rx frequency in each third of a cell's trials.
const DELTAS_HZ: [f32; 3] = [-13.0, 0.0, 7.0];

#[derive(Clone, Copy, PartialEq)]
enum Task {
    U1,
    U2,
    U3,
    U5,
}

impl Task {
    fn tag(self) -> &'static str {
        match self {
            Task::U1 => "u1",
            Task::U2 => "u2",
            Task::U3 => "u3",
            Task::U5 => "u5",
        }
    }
    fn depth(self) -> GridDepth {
        match self {
            Task::U2 => GridDepth::Deep,
            Task::U3 => GridDepth::Normal,
            _ => GridDepth::Fast,
        }
    }
    /// The Rx frequency the request names; u5 is the band with none.
    fn rx(self) -> Option<f32> {
        (self != Task::U5).then_some(RX_HZ)
    }
    /// The CSV's channel column: u5's is `awgn_n<stations>`, the others' `awgn` / `f<spread>`.
    fn chan_column(self) -> &'static str {
        if self == Task::U5 { "chan" } else { "channel" }
    }
}

/// Per `(submode, channel, snr)` cell: `(plain hits, any hits, trials, unexpected)`.
type Cell = (u32, u32, u32, u32);

struct Job {
    submode: String,
    chan: String,
    snr: i32,
    trial: u32,
    path: PathBuf,
}

/// What a file is expected to decode to: the messages, and for a single-station file the frequency.
fn expected(task: Task, chan: &str, trial: u32, per_block: u32) -> (Vec<String>, Option<f32>) {
    match task {
        Task::U2 => (
            vec!["K1ABC JA1ABC -15".into()],
            Some(freq_of(trial, per_block)),
        ),
        Task::U5 => {
            // q65sim names station k `CQ JL1N<KK> PM95`
            let n: u8 = chan
                .rsplit_once("_n")
                .and_then(|(_, n)| n.parse().ok())
                .unwrap_or(1);
            (
                (0..n)
                    .map(|i| format!("CQ JL1N{0}{0} PM95", (b'A' + i) as char))
                    .collect(),
                None,
            )
        }
        _ => (
            vec!["CQ JL1NIE PM95".into()],
            Some(freq_of(trial, per_block)),
        ),
    }
}

fn freq_of(trial: u32, per_block: u32) -> f32 {
    let block = ((trial - 1) / per_block.max(1)).min(2) as usize;
    RX_HZ + DELTAS_HZ[block]
}

/// `(plain hit, any hit, (unexpected without AP, unexpected))` for one file.
fn decode_one(
    task: Task,
    submode: &str,
    audio: &[f32],
    want: &(Vec<String>, Option<f32>),
    cq: &ApHint,
    qso: &[[i32; 63]],
) -> (bool, bool, (u32, u32)) {
    macro_rules! go {
        ($p:ty) => {{
            // As `q65sim` places the frame (`gen_q65_sweep_wavs.sh`): the search is around the nominal start.
            let nominal = (<$p as FrameLayout>::TX_START_OFFSET_S * 12_000.0) as usize;
            let mut req = DecodeRequest::<$p>::new(audio, 12_000, nominal, default_search_params())
                .ap_hint(cq)
                .depth(task.depth());
            if let Some(f) = task.rx() {
                req = req.rx_freq(f).ftol(FTOL_HZ);
            }
            // `jt9`'s command line turns the EME search ("Decode at 52 s", `emedelay = 2.5`) on for a 60 s Q65 and off for the
            // other periods (`jt9_params_init.f90`, `apply_per_mode_policy`); u2 runs the oracle build that has it on for
            // every period. The crate is given the same window.
            if task == Task::U2 {
                req = req.ap_list(qso);
            }
            if task == Task::U2 || submode.ends_with("60") {
                req = req.eme_delay(true);
            }
            req.decode()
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
    let (msgs, freq) = want;
    let is_want = |d: &mfsk_core::q65::Q65Result| {
        msgs.contains(&d.message) && freq.is_none_or(|f| (d.freq_hz - f).abs() <= HIT_TOL_HZ)
    };
    let found = |ap_too: bool| {
        msgs.iter().all(|m| {
            out.iter()
                .any(|d| (ap_too || !d.ap) && d.message == *m && is_want(d))
        })
    };
    let unexpected = |ap_too: bool| {
        out.iter()
            .filter(|d| (ap_too || !d.ap) && !is_want(d))
            .count() as u32
    };
    (
        found(false),
        found(true),
        (unexpected(false), unexpected(true)),
    )
}

fn run(task: Task) {
    let sub = format!("q65_{}_sweep", task.tag());
    let dir = common::sweep_dir("MFSK_Q65_UC_DIR", &sub);
    let Ok(entries) = std::fs::read_dir(&dir) else {
        eprintln!(
            "skipping q65_uc_{}: corpus dir not found at {:?}\nRun scripts/gen_q65_usecase_wavs.sh {}",
            task.tag(),
            dir,
            task.tag()
        );
        return;
    };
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
        // <submode>_<channel...>_<snr tag>_<trial>
        let t: Vec<&str> = rest.split('_').collect();
        if t.len() < 4 {
            continue;
        }
        let (Some(snr), Ok(trial)) = (parse_snr_tag(t[t.len() - 2]), t[t.len() - 1].parse::<u32>())
        else {
            continue;
        };
        jobs.push(Job {
            submode: t[0].to_string(),
            chan: t[1..t.len() - 2].join("_"),
            snr,
            trial,
            path,
        });
    }
    if jobs.is_empty() {
        eprintln!("skipping q65_uc_{}: no files in {:?}", task.tag(), dir);
        return;
    }
    // Trials per cell -> the size of each offset's third.
    let mut cell_trials: BTreeMap<(String, String, i32), u32> = BTreeMap::new();
    for j in &jobs {
        let n = cell_trials
            .entry((j.submode.clone(), j.chan.clone(), j.snr))
            .or_insert(0);
        *n = (*n).max(j.trial);
    }

    let cq = ApHint::new().with_call1("CQ");
    let qso = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");

    #[cfg(feature = "parallel")]
    use rayon::prelude::*;
    #[cfg(feature = "parallel")]
    let it = jobs.par_iter();
    #[cfg(not(feature = "parallel"))]
    let it = jobs.iter();
    let results: Vec<_> = it
        .filter_map(|j| {
            let audio = load_wav_f32_opt(&j.path)?;
            let per = cell_trials[&(j.submode.clone(), j.chan.clone(), j.snr)] / 3;
            let want = expected(task, &j.chan, j.trial, per);
            let (plain, any, extra) = decode_one(task, &j.submode, &audio, &want, &cq, &qso);
            Some((
                j.submode.clone(),
                j.chan.clone(),
                j.snr,
                j.trial,
                plain,
                any,
                extra,
            ))
        })
        .collect();

    let header = format!(
        "submode,{},mode,snr_db,trial,pass,extra",
        task.chan_column()
    );
    if let Some(mut f) = common::sweep_csv_writer("MFSK_Q65_UC_SUMMARY_CSV", &header) {
        for (sm, ch, snr, trial, plain, any, extra) in &results {
            writeln!(
                f,
                "{sm},{ch},plain,{snr},{trial},{},{}",
                *plain as u8, extra.0
            )
            .unwrap();
            writeln!(f, "{sm},{ch},cq,{snr},{trial},{},{}", *any as u8, extra.1).unwrap();
        }
    }

    let mut cells: BTreeMap<(String, String, i32), Cell> = BTreeMap::new();
    for (sm, ch, snr, _t, plain, any, extra) in &results {
        let c = cells.entry((sm.clone(), ch.clone(), *snr)).or_default();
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
    for ((sm, ch, snr), (plain, any, n, _)) in &cells {
        if (sm.clone(), ch.clone()) != last {
            println!(
                "\n-- Q65-{sm} {ch} --\n{:>6}  {:>10}  {:>10}",
                "SNR", "plain", "any"
            );
            last = (sm.clone(), ch.clone());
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
