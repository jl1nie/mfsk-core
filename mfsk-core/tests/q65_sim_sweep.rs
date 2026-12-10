//! Q65 AWGN SNR sweep against `q65sim`-generated signals, across all
//! ten sub-mode ZSTs this crate actually wires (`Q65a15`, `Q65a30`,
//! `Q65a60`, `Q65b60`, `Q65c60`, `Q65d60`, `Q65e60`, `Q65d120`,
//! `Q65e120`, `Q65a300`).
//!
//! This test is `#[ignore]` — run it manually when investigating Q65
//! sensitivity. `q65sim` is WSJT-X's canonical Q65 signal generator
//! (Fortran, `WSJT-X/lib/qra/q65/q65sim.f90`) and — unlike `jt9sim` —
//! has a real CMakeLists.txt target, so build it via the full WSJT-X
//! CMake build:
//!
//! ```sh
//! cmake --build ~/wsjtx-build --target q65sim -j"$(nproc)"
//! ```
//!
//! Then:
//!
//! ```sh
//! # 1. Generate WAVs (once, or when widening the SNR grid):
//! scripts/gen_q65_sweep_wavs.sh ~/wsjtx-build/q65sim
//!
//! # 2. Run the sweep:
//! cargo test --test q65_sim_sweep --release --features q65,fft-rustfft,uvpacket \
//!   -- --ignored --nocapture
//! ```
//!
//! (`MFSK_Q65_SWEEP_DIR` overrides the default corpus location
//! `../embedded-poc/assets/q65_sweep`, relative to `CARGO_MANIFEST_DIR`.)
//!
//! ## Scope: only the ten sub-modes actually wired
//!
//! WSJT-X's Q65 also supports other (period, sub-mode) combinations
//! (e.g. 15B/15C, 30B/30C/30D, most of 120/300's other letters), but
//! this crate only wires the 15 s / 30 s A sub-modes, all five 60 s
//! sub-modes, plus three longer-period scatter modes — Q65-120D
//! (10 GHz rainscatter), Q65-120E (6 m ionoscatter), Q65-300A
//! (optical scatter) — chosen because WSJT-X ships real off-air
//! reference recordings for exactly these three (see
//! `docs/reference/LIBRARY.md` §3.2). This sweep intentionally
//! covers only what's shipped, not a hypothetical superset — same
//! scoping call as `tests/jt65_sweep.rs`/`tests/jt9_sweep.rs`.
//!
//! ## AWGN-only; plain BP decode *and* the CQ-AP-hinted variant
//!
//! Reports two curves per sub-mode: `DecodeRequest::decode` (plain AWGN
//! Bessel + BP, no assumptions) and `DecodeRequest::ap_hint` with a
//! `call1 = "CQ"` hint. Both matter for a fair WSJT-X comparison —
//! see the issue #171 follow-up note below. Neither the fast-fading
//! nor full AP-list strategies are swept here (exercised separately
//! by `tests/q65_fast_fading.rs` / `tests/q65_ap_list.rs`, and don't
//! need an independent-reference generator sweep the same way since
//! they compose with this baseline path rather than replacing its
//! core FEC). All q65sim signals here are clean AWGN (fDop=0, no
//! Doppler/drift/tracking) — fading-channel sensitivity is a separate
//! axis already covered by the fast-fading test.
//!
//! ## Per-submode threshold grids
//!
//! Centred on `q65params.f90`'s analytical formula
//! (`-27 + 10*log10(7200/nsps)`, which depends only on T/R period,
//! not sub-mode letter — under pure AWGN, wider tone spacing doesn't
//! change matched-filter sensitivity, only Doppler/fading tolerance):
//! -21 dB for Q65-15A, -24 dB for Q65-30A, -27 dB for all five 60 s
//! sub-modes, -30 dB for Q65-120D/E, -35 dB for Q65-300A. The 120/300 s
//! configs use fewer trials (5 instead of 15) since their audio files
//! are proportionally longer and the fine-timing retry from issue
//! #171 multiplies decode cost further.
//!
//! ## Provenance (2026-07-19)
//!
//! Built after the JT65 (#24/#168) and JT9 sweep work in the same
//! session, prompted by the observation that Q65's only prior
//! independent-reference validation was 3 real off-air WSJT-X sample
//! recordings (`tests/q65_wsjtx_samples.rs`) plus a self-synth-only
//! "sweep" (`tests/q65_snr_sweep.rs`, own encoder + own AWGN — the
//! same self-roundtrip-blind pattern that hid the JT9 (#19) and JT65
//! interleave bugs). This sweep closes that gap with a real
//! independent-reference generator across every wired sub-mode.
//!
//! ## Issue #171 follow-up: the "plain vs plain" comparison was
//! ## partly a methodology gap, not just an implementation gap
//!
//! This sweep first found (and #171's fix narrowed) a real
//! fine-timing-precision bug in `coarse_search_for` — see the
//! CHANGELOG `## 0.7.5` entry. But after that fix, a residual gap
//! against WSJT-X's own `jt9 -3` remained at the deep end (e.g.
//! Q65-30A ~0% at -26 dB vs. WSJT-X's ~40%). Tracing further: `jt9`'s
//! default decode is not actually "plain" in the sense
//! `DecodeRequest::decode` (no AP hint) is — WSJT-X's Q65 decode chain always has access
//! to the free "CQ ??? ???" AP hypothesis (`aptype=1` in
//! `extract.f90`'s AP table, requiring no user-supplied callsign), so
//! *every* real decode attempt implicitly gets some AP-list benefit
//! for CQ-calling signals, whether or not the user configured `-c`/
//! `-x`. Re-measuring with `DecodeRequest::ap_hint` + a `"CQ"` hint
//! closes the remaining gap almost exactly: Q65-30A -26 dB 0%→40%
//! (WSJT-X: 40%), -25 dB 33%→93% (WSJT-X: 87%), -24 dB 93%→100%
//! (WSJT-X: 100%); Q65-60A -28 dB 47%→93%, -29 dB 7%→53%. This isn't
//! a reason to silently fold AP into the no-hint `decode()` path (the crate's
//! four decoder strategies stay deliberately separate,
//! `docs/reference/LIBRARY.md` §3.4) — it's a usage note: an
//! application wanting WSJT-X-equivalent behavior for CQ traffic
//! should call the AP-hinted path with at least a `"CQ"` hint, not
//! the plain one, the same way WSJT-X's own decoder always does
//! internally.
//!
//! Output is a recall table — no assertions, statistics only.

#![cfg(all(feature = "q65", any(feature = "fft-rustfft", feature = "fft-extern")))]

use std::path::PathBuf;

use mfsk_core::engine::FrameLayout;

#[allow(dead_code)]
mod common;
use common::{load_wav_f32_opt, parse_snr_tag};
use mfsk_core::__internal::q65::DecodeRequest;
use mfsk_core::msg::ApHint;
use mfsk_core::q65::search::default_search_params;
use mfsk_core::q65::{
    Q65a15, Q65a30, Q65a60, Q65a300, Q65b60, Q65c60, Q65d60, Q65d120, Q65e60, Q65e120,
};

const GOLDEN_MSG: &str = "CQ JL1NIE PM95";
const GOLDEN_FREQ_HZ: f32 = 1500.0;
const FREQ_TOL_HZ: f32 = 4.0;

const SUBMODES: &[&str] = &[
    "a15", "a30", "a60", "b60", "c60", "d60", "e60", "d120", "e120", "a300",
];

/// `q65_<submode>_<channel>_<snr_tag>_<trial>.wav`: the channel is `awgn`, or `f<spread>` for a Doppler spread of that many Hz (`scripts/gen_q65_sweep_wavs.sh`, `FDOP`).
fn split_channel(rest: &str) -> Option<(&str, &str, &str)> {
    if let Some((sm, tail)) = rest.split_once("_awgn_") {
        return Some((sm, "awgn", tail));
    }
    let (sm, tail) = rest.split_once("_f")?;
    let (spread, tail) = tail.split_once('_')?;
    spread.parse::<u32>().ok()?;
    Some((sm, &rest[sm.len() + 1..sm.len() + 2 + spread.len()], tail))
}

/// Parse `q65_<submode>_awgn_<snr_tag>_<trial>.wav`.
/// snr_tag: `m27` = -27, `p05` = +5.
/// `(plain_hit, cq_ap_hinted_hit, (unexpected without AP, unexpected))`: the decodes that are not the golden message at its frequency, which are all phantoms (the file holds
/// one signal): the `plain` column counts those found without AP, `cq` all of them, as `plain` and `cq` count hits (and as `jt9`'s q0 and q0-q3 do).
fn decode_wav_q65(submode: &str, audio: &[f32], cq_hint: &ApHint) -> (bool, bool, (u32, u32)) {
    let params = default_search_params();
    let hit = |freq_hz: f32, msg: &str| {
        msg == GOLDEN_MSG && (freq_hz - GOLDEN_FREQ_HZ).abs() <= FREQ_TOL_HZ
    };
    macro_rules! decode_both {
        ($p:ty) => {{
            // The nominal start as `q65sim` places the frame (0.5 s, or
            // 1.0 s from TR 60 s): the search is ±1 s around it (0.12.0),
            // so a nominal of 0 puts a TR>=60 frame at the window's edge.
            let nominal = (<$p as FrameLayout>::TX_START_OFFSET_S * 12_000.0) as usize;
            // One scan, as `jt9 -3` runs one: a hinted scan tries every
            // candidate without AP first (#555), so `plain` is a hit that
            // needed no AP (`q0`) and `cq` any hit (`q0` or `q1`).
            // `MFSK_Q65_SWEEP_RX=1500`: the Rx frequency `jt9 -f 1500 -F 20` is given (`nfqso`, `ntol`), which is
            // where `q65_dec0` decodes first.
            let mut req = DecodeRequest::<$p>::new(audio, 12_000, nominal, params).ap_hint(cq_hint);
            if let Some(f) = std::env::var("MFSK_Q65_SWEEP_RX").ok().and_then(|v| v.parse::<f32>().ok()) {
                req = req.rx_freq(f).ftol(20.0);
            }
            // `MFSK_Q65_SWEEP_OPTIONS=unsmoothed,admit`: the crate's own additions to `q65_dec0`, measured on the same files.
            if let Ok(o) = std::env::var("MFSK_Q65_SWEEP_OPTIONS") {
                req = req
                    .unsmoothed_sync(o.contains("unsmoothed"))
                    .admit_sync_peak(o.contains("admit"));
            }
            let out = req.decode();
            let plain = out.iter().any(|d| !d.ap && hit(d.freq_hz, &d.message));
            let cq = out.iter().any(|d| hit(d.freq_hz, &d.message));
            let phantoms = |ap_too: bool| {
                out.iter()
                    .filter(|d| (ap_too || !d.ap) && !hit(d.freq_hz, &d.message))
                    .count() as u32
            };
            (plain, cq, (phantoms(false), phantoms(true)))
        }};
    }
    match submode {
        "a15" => decode_both!(Q65a15),
        "a30" => decode_both!(Q65a30),
        "a60" => decode_both!(Q65a60),
        "b60" => decode_both!(Q65b60),
        "c60" => decode_both!(Q65c60),
        "d60" => decode_both!(Q65d60),
        "e60" => decode_both!(Q65e60),
        "d120" => decode_both!(Q65d120),
        "e120" => decode_both!(Q65e120),
        "a300" => decode_both!(Q65a300),
        _ => (false, false, (0, 0)),
    }
}

/// One WAV's parsed-from-filename metadata — split out from the
/// decode step so filename parsing (cheap, sequential) and
/// load+decode (expensive, parallelizable) don't share a loop.
/// Mirrors the `ft8_sweep.rs`/`ft4_sweep.rs` grouping pattern.
/// `((submode, channel, snr), trial, plain hit, cq hit, (unexpected plain, unexpected))`.
type Outcome = ((String, String, i32), u32, bool, bool, (u32, u32));

struct Job {
    submode: String,
    chan: String,
    snr: i32,
    trial: u32,
    path: PathBuf,
}

#[test]
#[ignore]
fn q65_awgn_snr_sweep() {
    run_sweep(
        common::sweep_dir("MFSK_Q65_SWEEP_DIR", "q65_sweep"),
        "awgn",
        "MFSK_Q65_SWEEP_SUMMARY_CSV",
    );
}

/// The same sweep over the Doppler-spread corpus (`q65_fading_sweep`, 5 and 20 Hz on the sub-modes built for it), groups `<submode>/f<spread>`. Its CSV has a `channel` column.
#[test]
#[ignore]
fn q65_fading_snr_sweep() {
    run_sweep(
        common::sweep_dir("MFSK_Q65_FADING_DIR", "q65_fading_sweep"),
        "fading",
        "MFSK_Q65_FADING_SUMMARY_CSV",
    );
}

fn run_sweep(dir: PathBuf, kind: &str, csv_env: &str) {
    let Ok(entries) = std::fs::read_dir(&dir) else {
        eprintln!(
            "skipping q65_awgn_snr_sweep: corpus dir not found at {:?}\n\
             Run scripts/gen_q65_sweep_wavs.sh ~/wsjtx-build/q65sim",
            dir
        );
        return;
    };

    let mut jobs = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(rest) = stem.strip_prefix("q65_") else {
            continue;
        };
        let Some((submode, chan, rest)) = split_channel(rest) else {
            continue;
        };
        if (kind == "awgn") != (chan == "awgn") {
            continue;
        }
        if !SUBMODES.contains(&submode) {
            continue;
        }
        let Some((tag, trial)) = rest.split_once('_') else {
            continue;
        };
        let Some(snr) = parse_snr_tag(tag) else {
            continue;
        };
        let Ok(trial) = trial.parse::<u32>() else {
            continue;
        };
        jobs.push(Job {
            submode: submode.to_string(),
            chan: chan.to_string(),
            snr,
            trial,
            path,
        });
    }

    let cq_hint = ApHint::new().with_call1("CQ");

    // Q65's per-file decode cost (two full scans — plain + CQ-AP-hinted
    // — over up to 293 s of audio for Q65-300A) makes the 1320-file
    // corpus impractically slow single-threaded; run the load+decode
    // step in parallel (`rayon`, gated by the crate's existing
    // `parallel` feature) same as `ft8_sweep.rs`/`ft4_sweep.rs`.
    #[cfg(feature = "parallel")]
    use rayon::prelude::*;

    #[cfg(feature = "parallel")]
    let results: Vec<Outcome> = jobs
        .par_iter()
        .filter_map(|job| {
            let audio = load_wav_f32_opt(&job.path)?;
            let (plain_hit, cq_hit, extra) = decode_wav_q65(&job.submode, &audio, &cq_hint);
            Some((
                (job.submode.clone(), job.chan.clone(), job.snr),
                job.trial,
                plain_hit,
                cq_hit,
                extra,
            ))
        })
        .collect();

    #[cfg(not(feature = "parallel"))]
    let results: Vec<Outcome> = jobs
        .iter()
        .filter_map(|job| {
            let audio = load_wav_f32_opt(&job.path)?;
            let (plain_hit, cq_hit, extra) = decode_wav_q65(&job.submode, &audio, &cq_hint);
            Some((
                (job.submode.clone(), job.chan.clone(), job.snr),
                job.trial,
                plain_hit,
                cq_hit,
                extra,
            ))
        })
        .collect();

    // Optional: MFSK_Q65_SWEEP_SUMMARY_CSV=/path/out.csv — two rows
    // per trial (mode=plain, mode=cq), see
    // `scripts/sweep-regression-check.py`.
    use std::io::Write;
    let fading = kind != "awgn";
    let mut csv = common::sweep_csv_writer(
        csv_env,
        if fading {
            "submode,channel,mode,snr_db,trial,pass,extra"
        } else {
            "submode,mode,snr_db,trial,pass,extra"
        },
    );
    if let Some(f) = csv.as_mut() {
        for ((sm, ch, snr), trial, plain_hit, cq_hit, extra) in &results {
            let g = if fading {
                format!("{sm},{ch}")
            } else {
                sm.clone()
            };
            writeln!(
                f,
                "{g},plain,{snr},{trial},{},{}",
                *plain_hit as u8, extra.0
            )
            .unwrap();
            writeln!(f, "{g},cq,{snr},{trial},{},{}", *cq_hit as u8, extra.1).unwrap();
        }
    }

    // (submode, channel, snr) -> (plain_hits, cq_hits, trials)
    let mut cells: std::collections::BTreeMap<(String, String, i32), (u32, u32, u32)> =
        std::collections::BTreeMap::new();
    let mut unexpected = 0u32;
    for (key, _trial, plain_hit, cq_hit, extra) in results {
        unexpected += extra.1;
        let cell = cells.entry(key).or_insert((0, 0, 0));
        cell.2 += 1;
        if plain_hit {
            cell.0 += 1;
        }
        if cq_hit {
            cell.1 += 1;
        }
    }

    if cells.is_empty() {
        eprintln!(
            "skipping the Q65 {kind} sweep: no matching q65_*.wav files found in {:?}",
            dir
        );
        return;
    }

    println!("Q65 {kind} SNR sweep — {:?}", dir);
    println!("unexpected decodes (any message but the golden one): {unexpected}");
    println!(
        "(plain = DecodeRequest::decode; CQ = DecodeRequest::ap_hint + \"CQ\" hint — see module docs, issue #171)"
    );
    let mut groups: Vec<(String, String)> = cells
        .keys()
        .map(|(sm, ch, _)| (sm.clone(), ch.clone()))
        .collect();
    groups.dedup();
    groups.sort_by_key(|(sm, ch)| {
        (
            SUBMODES.iter().position(|s| s == sm).unwrap_or(usize::MAX),
            ch.clone(),
        )
    });
    for (submode, chan) in &groups {
        println!("\n-- Q65-{submode} {chan} --");
        println!(
            "{:>6}  {:>12}  {:>6}  {:>12}  {:>6}",
            "SNR", "plain hits", "pct", "CQ hits", "pct"
        );
        for ((sm, ch, snr), (plain_hits, cq_hits, trials)) in &cells {
            if sm != submode || ch != chan {
                continue;
            }
            let plain_pct = *plain_hits as f32 / *trials as f32 * 100.0;
            let cq_pct = *cq_hits as f32 / *trials as f32 * 100.0;
            println!(
                "{:>+5}dB  {:>12}  {:5.1}%  {:>12}  {:5.1}%",
                snr,
                format!("{plain_hits}/{trials}"),
                plain_pct,
                format!("{cq_hits}/{trials}"),
                cq_pct
            );
        }
    }
}
