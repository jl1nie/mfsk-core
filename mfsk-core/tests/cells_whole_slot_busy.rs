// SPDX-License-Identifier: GPL-3.0-only
//! Tier B: the FT8 cells flow's whole-slot subtraction (`SicOptions::with_whole_slot`) on ft8_lib's 38 busy recordings (`embedded-poc/assets/ft8_lib_busy/`,
//! MIT) against `jt9`'s decodes of them (`tests/fixtures/ft8_lib_busy_jt9_beta6.tsv`, as `ft8_busy_recordings_vs_jt9.rs`): the precision guard of that strategy where
//! it decodes differently from the streamed passes (on the three short recordings of `cells_flow_host_reference.rs` it decodes the same sets).
//!
//! `p0_window` with 4 passes, streamed and whole slot (+10 dB refined), measured 2026-12-04: **903 -> 938** of `jt9`'s 1 056 (hash-blind text), one `jt9` decode the
//! streamed passes had lost (`test_19` `UY7IV SQ9JJR JO90`), 11 decodes `jt9` lacks that the streamed passes make too, and 3 only the whole slot makes, each attested
//! in [`ATTESTED`]. **Fails if** the whole slot decodes text `jt9` lacks that the streamed passes do not make and [`ATTESTED`] does not name (a phantom of this
//! strategy), or its hits fall under [`MIN_HITS`].
//!
//! **`mfsk-serve`'s FT8 SIC** ([`serve_options`]: the OSD at once, 3 passes, the third at most 8 candidates; measured 2026-12-05): 952 of the 1 056, 18 decodes `jt9`
//! lacks, 13 of them made by the `p0_window` runs too and 5 attested in [`ATTESTED_SERVE`]. **Fails if** it decodes text `jt9` lacks that neither `p0_window` run
//! makes and neither list names, or its hits fall under [`MIN_HITS_SERVE`].
#![cfg(all(
    feature = "cells-flow",
    feature = "internal-testing",
    feature = "fft-rustfft"
))]

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::ft8::decode_block::{
    CellsOptions, Ft8Rate, GatedSearch, OsdOptions, OsdSeeds, SicOptions, decode_block_cells_with,
};
use mfsk_core::msg::wsjt77::unpack77;
use std::collections::BTreeSet;

const REFERENCE: &str = include_str!("fixtures/ft8_lib_busy_jt9_beta6.tsv");

/// The whole slot's hits, measured (938).
const MIN_HITS: usize = 938;
/// `mfsk-serve`'s configuration's hits ([`serve_options`]), measured 2026-12-05 (952).
const MIN_HITS_SERVE: usize = 952;

/// Decodes `jt9` lacks that [`serve_options`] makes and neither `p0_window` run does, with what says they are real.
const ATTESTED_SERVE: &[(&str, &str, &str)] = &[
    (
        "test_16",
        "CQ YC6RMT NJ81",
        "jt9's text in test_34 at 991 Hz",
    ),
    (
        "test_36",
        "CQ YC6RMT NJ81",
        "jt9's text in test_34 at 991 Hz",
    ),
    (
        "test_23",
        "YC6RMT IK3JLT JN65",
        "jt9's text in test_17 to test_37 (odd slots) at 992 Hz",
    ),
    (
        "test_23",
        "YC6RMT IZ7NLM -22",
        "jt9's text in test_17 to test_29 (odd slots) at 990 Hz",
    ),
    (
        "test_38",
        "<...> ZY50Y 73",
        "the QSO after jt9's <...> ZY50Y RR73 in test_06 and test_26 (even slots)",
    ),
];

/// Decodes `jt9` lacks that only the whole slot makes, with what says they are real (no ground truth exists for these recordings).
const ATTESTED: &[(&str, &str, &str)] = &[
    (
        "test_07",
        "EA9ACD HA5LGO -13",
        "jt9's text in test_01 at 1 292 Hz",
    ),
    (
        "test_18",
        "R8AU EA3YE JN11",
        "jt9's text in test_20; the QSO runs on to test_24",
    ),
    (
        "test_24",
        "F6HUK R4IG LO43",
        "R4IG at LO43 in jt9's test_38 (SV2BRA R4IG LO43)",
    ),
];

/// A message with every `<...>` and `<CALL>` read as `<...>` (`jt9` prints `<...>` for a hash it has not learned; `ft8_busy_recordings_vs_jt9.rs`).
fn hash_blind(msg: &str) -> String {
    let mut out = String::with_capacity(msg.len());
    let mut in_hash = false;
    for c in msg.split_whitespace().collect::<Vec<_>>().join(" ").chars() {
        match (c, in_hash) {
            ('<', false) => {
                in_hash = true;
                out.push_str("<...>");
            }
            ('>', true) => in_hash = false,
            (_, true) => {}
            (_, false) => out.push(c),
        }
    }
    out
}

fn run(file: &str, sic: SicOptions) -> BTreeSet<String> {
    run_with(file, &CellsOptions::p0_window().with_sic(Some(sic)), 30)
}

/// `mfsk-serve`'s FT8 `slot_sic` configuration (`apps/serve/src/stream.rs`): `p1_late` with the OSD at once (`ft8b.f90`'s seeds), 100 candidates searched, 3 passes of
/// the whole-slot subtraction, the third at most 8 candidates (`SicOptions::with_later_cap`). On the whole slot (serve runs it at 13.6 s and the tail decodes the rest).
fn serve_options() -> CellsOptions {
    CellsOptions::p1_late()
        .with_osd(OsdOptions::Inline {
            seeds: OsdSeeds::Faithful,
        })
        .with_sic(Some(
            SicOptions::new(3)
                .with_whole_slot(Some(10.0))
                .with_later_cap(8),
        ))
}

fn run_with(file: &str, options: &CellsOptions, keep: usize) -> BTreeSet<String> {
    let p = format!(
        "{}/../embedded-poc/assets/ft8_lib_busy/{file}.wav",
        env!("CARGO_MANIFEST_DIR")
    );
    let w = std::fs::read(&p).unwrap_or_else(|e| panic!("vendored {p}: {e}"));
    let s: Vec<i16> = w[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .take(180_000)
        .map(|b| i16::from_le_bytes(*b))
        .collect();
    let a8 = resample_to_8k(&s, 12_000);
    decode_block_cells_with(
        &a8,
        Ft8Rate::Hz8000,
        &GatedSearch::new(200.0, 3000.0, 1.3, keep),
        options,
    )
    .unwrap()
    .iter()
    .filter_map(|d| unpack77(d.message77()))
    .map(|m| hash_blind(&m))
    .collect()
}

#[test]
fn the_whole_slot_subtraction_on_the_busy_recordings() {
    let (mut hits, mut hits_s, mut hits_c, mut n_ref) = (0usize, 0usize, 0usize, 0usize);
    let (mut unexplained, mut beyond) = (Vec::new(), Vec::new());
    for i in 1..=38 {
        let file = format!("test_{i:02}");
        let want: BTreeSet<String> = REFERENCE
            .lines()
            .filter(|l| !l.starts_with('#') && !l.is_empty())
            .map(|l| l.split('\t').collect::<Vec<_>>())
            .filter(|f| f[0] == file)
            .map(|f| hash_blind(f[4]))
            .collect();
        n_ref += want.len();
        let streamed = run(&file, SicOptions::new(4));
        let whole = run(&file, SicOptions::new(4).with_whole_slot(Some(10.0)));
        hits_s += streamed.intersection(&want).count();
        hits += whole.intersection(&want).count();
        let serve = run_with(&file, &serve_options(), 100);
        hits_c += serve.intersection(&want).count();
        for m in serve.difference(&want) {
            let attested = ATTESTED
                .iter()
                .chain(ATTESTED_SERVE)
                .any(|(f, t, _)| *f == file && t == m);
            if !streamed.contains(m) && !whole.contains(m) && !attested {
                beyond.push(format!("{file} {m}"));
            }
        }
        for m in whole.difference(&want).filter(|m| !streamed.contains(*m)) {
            if !ATTESTED.iter().any(|(f, t, _)| *f == file && t == m) {
                unexplained.push(format!("{file} {m}"));
            }
        }
    }
    println!("hits: streamed {hits_s}, whole slot {hits}, mfsk-serve's {hits_c} of {n_ref}");
    assert!(
        beyond.is_empty(),
        "decodes jt9 lacks that only mfsk-serve's configuration makes: {beyond:?}"
    );
    assert!(
        unexplained.is_empty(),
        "decodes jt9 lacks that only the whole slot makes: {unexplained:?}"
    );
    assert!(
        hits >= MIN_HITS,
        "whole slot {hits} of {n_ref}, floor {MIN_HITS}"
    );
    assert!(
        hits_c >= MIN_HITS_SERVE,
        "mfsk-serve's {hits_c} of {n_ref}, floor {MIN_HITS_SERVE}"
    );
}
