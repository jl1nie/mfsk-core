//! Tier C (`#[ignore]`d): FST4, FST4W, JT65, JT9, WSPR and FT4 by use, against `jt9` / `wsprd` v3.3.0-beta13 through
//! `scripts/upstream-baseline.py` (tasks `fst4/u1`..`ft4/u2` in `scripts/upstream_tasks.json`; corpora from
//! `scripts/gen_usecase_wavs.py`).
//!
//! Every file is its own pattern (message, frequency, DT, fading, drift, station set, noise) and `truth.tsv` says what it holds,
//! one row per (file, station). The decoder is the public one, `AnyDecoder::new(mode, DecodeParams)`, given what the `jt9` command
//! line gives (the parameter block of `jt9_params_init.f90`): the band (`-L`/`-H`, default 200-4000), the Rx frequency (`-f`,
//! default 1500) and tolerance (`-F`), the depth (`-d 3`), `-c` / `-x` / `-g` as the station and the QSO partner (the file's own
//! QSO context where the task has one; `jt9`'s default `mycall` K1ABC otherwise). AP stays at `ApMode::Full`, `jt9`'s default.
//!
//! A station is found when a decode carries its message within `tol_hz` of its frequency; "unexpected" is any decode that is no
//! station's message (counted on the first station's row of a file). A single-station task has one row a file (trial = the
//! file's number), a crowded one a row per station (trial = number * 100 + station, the station's own SNR).
//! `MFSK_USECASE_SUMMARY_CSV` is the summary the baseline script reads; the verdict is `upstream-baseline.py compare`'s.

#![cfg(all(feature = "full", any(feature = "fft-rustfft", feature = "fft-extern")))]

use std::io::Write;
use std::path::PathBuf;

use mfsk_core::Mode;
use mfsk_core::decoder::{AnyDecoder, DecodeParams, Depth, QsoProgress, SlotInput};

#[allow(dead_code)]
mod common;
use common::corpus_truth::{self, Truth};

#[derive(Clone, Copy)]
struct Task {
    tag: &'static str,
    /// `-L` / `-H`
    band: (f32, f32),
    /// `-F`, with `-f 1500` always (`jt9`'s default `nrxfreq`)
    tol: Option<f32>,
    /// the file's QSO context goes in as `-c -x -g`
    qso: bool,
    /// the group columns of the baseline CSV, in the task's order: period, chan, where, size
    groups: &'static [&'static str],
}

const TASKS: &[Task] = &[
    Task {
        tag: "fst4_u1",
        band: (200.0, 4000.0),
        tol: Some(20.0),
        qso: true,
        groups: &["period", "chan", "where"],
    },
    Task {
        tag: "fst4_u2",
        band: (200.0, 3000.0),
        tol: None,
        qso: false,
        groups: &["period", "size"],
    },
    Task {
        tag: "fst4w_u1",
        band: (200.0, 4000.0),
        tol: Some(100.0),
        qso: false,
        groups: &["period", "chan"],
    },
    Task {
        tag: "fst4w_u2",
        band: (200.0, 4000.0),
        tol: Some(100.0),
        qso: false,
        groups: &["period", "size"],
    },
    Task {
        tag: "jt65_u1",
        band: (200.0, 4000.0),
        tol: Some(20.0),
        qso: true,
        groups: &["period", "where"],
    },
    Task {
        tag: "jt65_u2",
        band: (200.0, 4000.0),
        tol: Some(20.0),
        qso: true,
        groups: &["period", "where"],
    },
    Task {
        tag: "jt9_u1",
        band: (200.0, 3000.0),
        tol: None,
        qso: false,
        groups: &["where"],
    },
    Task {
        tag: "jt9_u2",
        band: (200.0, 3000.0),
        tol: None,
        qso: false,
        groups: &["size"],
    },
    Task {
        tag: "wspr_u1",
        band: (1400.0, 1600.0),
        tol: None,
        qso: false,
        groups: &[],
    },
    Task {
        tag: "wspr_u2",
        band: (1400.0, 1600.0),
        tol: None,
        qso: false,
        groups: &["size"],
    },
    Task {
        tag: "ft4_u1",
        band: (200.0, 3000.0),
        tol: None,
        qso: false,
        groups: &["chan", "where"],
    },
    Task {
        tag: "ft4_u2",
        band: (200.0, 3000.0),
        tol: None,
        qso: false,
        groups: &["size"],
    },
];

fn mode_of(proto: &str, period: &str) -> Mode {
    match (proto, period) {
        ("fst4", "15") => Mode::Fst4S15,
        ("fst4", "30") => Mode::Fst4S30,
        ("fst4", "60") => Mode::Fst4S60,
        ("fst4", "120") => Mode::Fst4S120,
        ("fst4", "300") => Mode::Fst4S300,
        ("fst4w", "120") => Mode::Fst4W120,
        ("fst4w", "300") => Mode::Fst4W300,
        ("jt65", _) => Mode::Jt65,
        ("jt9", _) => Mode::Jt9,
        ("wspr", _) => Mode::Wspr,
        ("ft4", _) => Mode::Ft4,
        _ => panic!("no mode for {proto} {period}"),
    }
}

struct Job {
    group: Vec<String>,
    mode: Mode,
    file: String,
    trial: u32,
    path: PathBuf,
}

/// `(hit, unexpected)` per station of the file.
fn score(task: Task, mode: Mode, audio: &[i16], stations: &[Truth]) -> Vec<(bool, u32)> {
    let first = &stations[0];
    let mut p = DecodeParams::for_band(task.band)
        .depth(Depth::Deep)
        .rx_freq(1500.0);
    if let Some(t) = task.tol {
        p = p.tol(t);
    }
    p = if task.qso {
        p.station(&first.my, "")
            .qso(&first.his, &first.grid, QsoProgress::Calling)
    } else {
        p.station("K1ABC", "")
    };
    let mut dec = AnyDecoder::new(mode, p);
    // Diagnostic overrides of the JT65 coarse search (env, unset = the crate's defaults).
    if let mfsk_core::decoder::AnyExtras::Jt65(e) = dec.extras_mut() {
        if let Some(v) = std::env::var("MFSK_UC_JT65_MAXCAND")
            .ok()
            .and_then(|v| v.parse().ok())
        {
            e.search.max_candidates = Some(v);
        }
        if let Some(v) = std::env::var("MFSK_UC_JT65_THRESH")
            .ok()
            .and_then(|v| v.parse().ok())
        {
            e.search.score_threshold = Some(v);
        }
    }
    let out = dec.decode(&SlotInput::i16(audio));
    let known: Vec<&str> = stations.iter().map(|s| s.msg.as_str()).collect();
    let extra = {
        let mut seen: Vec<&str> = Vec::new();
        for r in &out.rows {
            let t = r.decoded.text.as_str();
            if !known.contains(&t) && !seen.contains(&t) {
                seen.push(t);
            }
        }
        if !seen.is_empty() {
            let at: Vec<String> = out
                .rows
                .iter()
                .filter(|r| !known.contains(&r.decoded.text.as_str()))
                .map(|r| {
                    format!(
                        "{} @{:.1}Hz dt{:.2} snr{:.0}",
                        r.decoded.text, r.decoded.freq_hz, r.decoded.dt_sec, r.decoded.snr_db
                    )
                })
                .collect();
            eprintln!(
                "unexpected decodes {at:?} (truth {known:?}, f {} Hz, snr {})",
                first.freq_hz, first.snr_db
            );
        }
        seen.len() as u32
    };
    stations
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let hit = out.rows.iter().any(|r| {
                r.decoded.text == s.msg && (r.decoded.freq_hz - s.freq_hz).abs() <= s.tol_hz
            });
            (hit, if i == 0 { extra } else { 0 })
        })
        .collect()
}

fn run(task: Task) {
    let dir = common::sweep_dir("MFSK_USECASE_DIR", &format!("{}_sweep", task.tag));
    let Ok(entries) = std::fs::read_dir(&dir) else {
        eprintln!(
            "skipping uc_{}: corpus dir not found at {dir:?}\nRun scripts/gen_usecase_wavs.py",
            task.tag
        );
        return;
    };
    if !dir.join("truth.tsv").exists() {
        // a clean checkout has the directory (its .gitignore) and no corpus
        eprintln!("skipping uc_{}: no truth.tsv in {dir:?}", task.tag);
        return;
    }
    let truth = corpus_truth::load_stations(&dir);
    let (proto, u) = task.tag.split_once('_').unwrap();
    let prefix = format!("{proto}_{u}_");
    let mut jobs = Vec::new();
    for e in entries.flatten() {
        let path = e.path();
        let Some(stem) = path
            .file_stem()
            .and_then(|s| s.to_str())
            .map(str::to_string)
        else {
            continue;
        };
        let Some(rest) = stem.strip_prefix(&prefix) else {
            continue;
        };
        if path.extension().and_then(|x| x.to_str()) != Some("wav") {
            continue;
        }
        let t: Vec<&str> = rest.split('_').collect();
        let trial: u32 = t[t.len() - 1].parse().unwrap();
        let crowd = t.len() == 3 && t[1].starts_with('n');
        let (chan, where_, size) = if crowd {
            (String::new(), String::new(), t[1][1..].to_string())
        } else {
            let has_where = matches!(t[t.len() - 3], "near" | "far");
            let mid_end = t.len() - 2 - has_where as usize;
            (
                t[1..mid_end].join("_"),
                if has_where {
                    t[t.len() - 3].to_string()
                } else {
                    String::new()
                },
                String::new(),
            )
        };
        let group = task
            .groups
            .iter()
            .map(|g| match *g {
                "period" => t[0].to_string(),
                "chan" => chan.clone(),
                "where" => where_.clone(),
                "size" => size.clone(),
                other => panic!("group {other}"),
            })
            .collect();
        jobs.push(Job {
            group,
            mode: mode_of(proto, t[0]),
            file: stem,
            trial,
            path,
        });
    }
    if jobs.is_empty() {
        eprintln!("skipping uc_{}: no files in {dir:?}", task.tag);
        return;
    }
    #[cfg(feature = "parallel")]
    use rayon::prelude::*;
    #[cfg(feature = "parallel")]
    let it = jobs.par_iter();
    #[cfg(not(feature = "parallel"))]
    let it = jobs.iter();
    let results: Vec<_> = it
        .filter_map(|j| {
            let audio = common::load_wav_i16_opt(&j.path)?;
            let st = truth.get(&j.file)?;
            Some((j, score(task, j.mode, &audio, st), st))
        })
        .collect();

    let header = task
        .groups
        .iter()
        .copied()
        .chain(["snr_db", "trial", "pass", "extra"])
        .collect::<Vec<_>>()
        .join(",");
    let mut cells: std::collections::BTreeMap<(Vec<String>, i32), (u32, u32)> = Default::default();
    let mut unexpected = 0;
    let csv = common::sweep_csv_writer("MFSK_USECASE_SUMMARY_CSV", &header);
    let mut csv = csv;
    for (j, res, st) in &results {
        for (k, ((hit, extra), s)) in res.iter().zip(st.iter()).enumerate() {
            let snr = s.snr_db.round() as i32;
            let trial = if res.len() > 1 || task.tag.ends_with("u2") && task.tag != "jt65_u2" {
                j.trial * 100 + k as u32
            } else {
                j.trial
            };
            if let Some(f) = csv.as_mut() {
                let mut cols = j.group.clone();
                cols.extend([
                    snr.to_string(),
                    trial.to_string(),
                    (*hit as u8).to_string(),
                    extra.to_string(),
                ]);
                writeln!(f, "{}", cols.join(",")).unwrap();
            }
            let c = cells.entry((j.group.clone(), snr)).or_default();
            c.0 += *hit as u32;
            c.1 += 1;
            unexpected += extra;
        }
    }
    println!(
        "use case {} — {dir:?}\nunexpected decodes: {unexpected}",
        task.tag
    );
    let mut last: Option<Vec<String>> = None;
    for ((g, snr), (hits, n)) in &cells {
        if last.as_ref() != Some(g) {
            println!("\n-- {} {} --", task.tag, g.join(" "));
            last = Some(g.clone());
        }
        println!("{snr:>+5}dB  {hits}/{n}");
    }
}

fn task(tag: &str) -> Task {
    *TASKS.iter().find(|t| t.tag == tag).unwrap()
}

macro_rules! uc {
    ($name:ident, $tag:literal) => {
        #[test]
        #[ignore]
        fn $name() {
            run(task($tag));
        }
    };
}
uc!(uc_fst4_u1, "fst4_u1");
uc!(uc_fst4_u2, "fst4_u2");
uc!(uc_fst4w_u1, "fst4w_u1");
uc!(uc_fst4w_u2, "fst4w_u2");
uc!(uc_jt65_u1, "jt65_u1");
uc!(uc_jt65_u2, "jt65_u2");
uc!(uc_jt9_u1, "jt9_u1");
uc!(uc_jt9_u2, "jt9_u2");
uc!(uc_wspr_u1, "wspr_u1");
uc!(uc_wspr_u2, "wspr_u2");
uc!(uc_ft4_u1, "ft4_u1");
uc!(uc_ft4_u2, "ft4_u2");
