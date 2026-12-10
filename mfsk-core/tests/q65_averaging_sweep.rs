//! Tier C (`#[ignore]`d): Q65 averaging against `jt9` b13, task `q65/u4` (#796). `scripts/gen_q65_averaging_wavs.sh` writes
//! sequences of 5 periods of one QSO message (`K1ABC JA1ABC -15`), each period with its own noise, a few dB under the
//! single-period threshold; `jt9 -3 -d 17 -c K1ABC -x JA1ABC -g PM95 -f 1500 -F 20` is run over the 5 files of a
//! sequence in order (one process, so its averaging state carries over), and this test runs the crate's
//! [`MultiPeriodRequest`] over the same sequence with the same Rx frequency, F Tol and the QSO's AP list.
//!
//! The metric is "decoded by period k" for k = 1..5: the message is in the decodes of period 1..k (either side's single
//! period decode counts, as it does in WSJT-X's window). The crate side runs the prefix of k periods for each k and
//! takes the union. Rows: `submode,chan,mode=k<k>,snr_db,trial=<sequence>,pass,extra` -- `extra` is the number of
//! distinct other messages decoded in any period (there are none in the files).
//!
//! A sequence's first third sits at 1500-13 Hz, the second at 1500, the last at 1500+7 Hz (`gen_q65_averaging_wavs.sh`);
//! a decode counts when its frequency is within 4 Hz of that.

#![cfg(all(feature = "q65", any(feature = "fft-rustfft", feature = "fft-extern")))]

use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;
use std::path::PathBuf;

use mfsk_core::__internal::q65::MultiPeriodRequest;
use mfsk_core::engine::FrameLayout;
use mfsk_core::q65::search::default_search_params;
use mfsk_core::q65::{Q65a30, Q65a60, Q65d60, standard_qso_codewords};

#[allow(dead_code)]
mod common;
use common::{load_wav_f32_opt, parse_snr_tag};

const MSG: &str = "K1ABC JA1ABC -15";
const PERIODS: usize = 5;
const PER_DELTA: u32 = 3;
const DELTAS_HZ: [f32; 3] = [-13.0, 0.0, 7.0];
const HIT_TOL_HZ: f32 = 4.0;

/// `(submode, channel, snr, sequence)` -> the sequence's `(period, path)` files.
type SeqKey = (String, String, i32, u32);

struct Seq {
    submode: String,
    chan: String,
    snr: i32,
    seq: u32,
    paths: Vec<PathBuf>,
}

/// The prefix-union decode of one sequence: `(first period by which MSG was decoded, distinct unexpected messages)`.
fn decode_sequence(
    submode: &str,
    audio: &[Vec<f32>],
    seq: u32,
    qso: &[[i32; 63]],
) -> (Option<usize>, u32) {
    let freq = 1500.0 + DELTAS_HZ[(((seq - 1) / PER_DELTA) as usize).min(2)];
    macro_rules! go {
        ($p:ty) => {{
            let nominal = (<$p as FrameLayout>::TX_START_OFFSET_S * 12_000.0) as usize;
            let mut first = None;
            let mut other: BTreeSet<String> = BTreeSet::new();
            for k in 1..=audio.len() {
                let slots: Vec<&[f32]> = audio[..k].iter().map(|a| a.as_slice()).collect();
                let out = MultiPeriodRequest::<$p>::new(&slots, 12_000, nominal, default_search_params())
                    .ap_list(qso)
                    // `jt9`'s command line: the EME search on for a 60 s Q65 only (`jt9_params_init.f90`)
                    .eme_delay(stringify!($p).ends_with("60"))
                    .rx_freq(1500.0)
                    .ftol(20.0)
                    .decode();
                for d in &out {
                    if d.message == MSG && (d.freq_hz - freq).abs() <= HIT_TOL_HZ {
                        first.get_or_insert(k);
                    } else {
                        other.insert(d.message.clone());
                    }
                }
            }
            (first, other.len() as u32)
        }};
    }
    match submode {
        "a30" => go!(Q65a30),
        "a60" => go!(Q65a60),
        "d60" => go!(Q65d60),
        _ => (None, 0),
    }
}

#[test]
#[ignore]
fn q65_uc_u4() {
    let dir = common::sweep_dir("MFSK_Q65_UC_DIR", "q65_u4_sweep");
    let Ok(entries) = std::fs::read_dir(&dir) else {
        eprintln!(
            "skipping q65_uc_u4: corpus dir not found at {dir:?}\nRun scripts/gen_q65_averaging_wavs.sh"
        );
        return;
    };
    // q65_u4_<submode>_<chan>_<snr>_s<seq>_p<period>
    let mut groups: BTreeMap<SeqKey, Vec<(usize, PathBuf)>> = BTreeMap::new();
    for e in entries.flatten() {
        let path = e.path();
        let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(rest) = stem.strip_prefix("q65_u4_") else {
            continue;
        };
        let t: Vec<&str> = rest.split('_').collect();
        if t.len() < 5 {
            continue;
        }
        let (Some(snr), Some(seq), Some(p)) = (
            parse_snr_tag(t[t.len() - 3]),
            t[t.len() - 2]
                .strip_prefix('s')
                .and_then(|s| s.parse::<u32>().ok()),
            t[t.len() - 1]
                .strip_prefix('p')
                .and_then(|s| s.parse::<usize>().ok()),
        ) else {
            continue;
        };
        groups
            .entry((t[0].to_string(), t[1..t.len() - 3].join("_"), snr, seq))
            .or_default()
            .push((p, path));
    }
    let seqs: Vec<Seq> = groups
        .into_iter()
        .filter_map(|((submode, chan, snr, seq), mut v)| {
            v.sort();
            (v.len() == PERIODS).then(|| Seq {
                submode,
                chan,
                snr,
                seq,
                paths: v.into_iter().map(|(_, p)| p).collect(),
            })
        })
        .collect();
    if seqs.is_empty() {
        eprintln!("skipping q65_uc_u4: no complete sequences in {dir:?}");
        return;
    }
    let qso = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");

    #[cfg(feature = "parallel")]
    use rayon::prelude::*;
    #[cfg(feature = "parallel")]
    let it = seqs.par_iter();
    #[cfg(not(feature = "parallel"))]
    let it = seqs.iter();
    let results: Vec<_> = it
        .filter_map(|s| {
            let audio: Option<Vec<Vec<f32>>> = s.paths.iter().map(load_wav_f32_opt).collect();
            let (first, extra) = decode_sequence(&s.submode, &audio?, s.seq, &qso);
            Some((
                s.submode.clone(),
                s.chan.clone(),
                s.snr,
                s.seq,
                first,
                extra,
            ))
        })
        .collect();

    if let Some(mut f) = common::sweep_csv_writer(
        "MFSK_Q65_UC_SUMMARY_CSV",
        "submode,chan,mode,snr_db,trial,pass,extra",
    ) {
        for (sm, ch, snr, seq, first, extra) in &results {
            for k in 1..=PERIODS {
                let hit = first.is_some_and(|p| p <= k);
                writeln!(f, "{sm},{ch},k{k},{snr},{seq},{},{extra}", hit as u8).unwrap();
            }
        }
    }

    // by period: (submode, chan, snr) -> hits per k
    let mut cells: BTreeMap<(String, String, i32), ([u32; PERIODS], u32)> = BTreeMap::new();
    let mut unexpected = 0;
    for (sm, ch, snr, _seq, first, extra) in &results {
        let c = cells.entry((sm.clone(), ch.clone(), *snr)).or_default();
        c.1 += 1;
        unexpected += extra;
        for k in 1..=PERIODS {
            c.0[k - 1] += first.is_some_and(|p| p <= k) as u32;
        }
    }
    println!("Q65 averaging (u4) — {dir:?}\nunexpected decodes: {unexpected}");
    let mut last = (String::new(), String::new());
    for ((sm, ch, snr), (hits, n)) in &cells {
        if (sm.clone(), ch.clone()) != last {
            println!("\n-- Q65-{sm} {ch} -- decoded by period 1..5 --");
            last = (sm.clone(), ch.clone());
        }
        let row: Vec<String> = hits.iter().map(|h| format!("{h}/{n}")).collect();
        println!("{snr:>+5}dB  {}", row.join("  "));
    }
}
