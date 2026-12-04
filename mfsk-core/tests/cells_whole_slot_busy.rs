// SPDX-License-Identifier: GPL-3.0-only
//! Tier B: the FT8 cells flow's whole-slot subtraction (`SicOptions::with_whole_slot`) on ft8_lib's 38 busy recordings (`embedded-poc/assets/ft8_lib_busy/`,
//! MIT) against `jt9`'s decodes of them (`tests/fixtures/ft8_lib_busy_jt9_beta6.tsv`, as `ft8_busy_recordings_vs_jt9.rs`): the precision guard of that strategy where
//! it decodes differently from the streamed passes (on the three short recordings of `cells_flow_host_reference.rs` it decodes the same sets).
//!
//! `p0_window` with 4 passes, streamed and whole slot (+10 dB refined), measured 2026-12-04: **903 -> 938** of `jt9`'s 1 056 (hash-blind text), one `jt9` decode the
//! streamed passes had lost (`test_19` `UY7IV SQ9JJR JO90`), 11 decodes `jt9` lacks that the streamed passes make too, and 3 only the whole slot makes, each attested
//! in [`ATTESTED`]. **Fails if** the whole slot decodes text `jt9` lacks that the streamed passes do not make and [`ATTESTED`] does not name (a phantom of this
//! strategy), or its hits fall under [`MIN_HITS`].
#![cfg(all(
    feature = "cells-flow",
    feature = "internal-testing",
    feature = "fft-rustfft"
))]

use mfsk_core::engine::dsp::resample::resample_to_8k;
use mfsk_core::ft8::decode_block::{
    CellsOptions, Ft8Rate, GatedSearch, SicOptions, decode_block_cells_with,
};
use mfsk_core::msg::wsjt77::unpack77;
use std::collections::BTreeSet;

const REFERENCE: &str = include_str!("fixtures/ft8_lib_busy_jt9_beta6.tsv");

/// The whole slot's hits, measured (938).
const MIN_HITS: usize = 938;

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
        &GatedSearch::new(200.0, 3000.0, 1.3, 30),
        &CellsOptions::p0_window().with_sic(Some(sic)),
    )
    .unwrap()
    .iter()
    .filter_map(|d| unpack77(d.message77()))
    .map(|m| hash_blind(&m))
    .collect()
}

#[test]
fn the_whole_slot_subtraction_on_the_busy_recordings() {
    let (mut hits, mut hits_s, mut n_ref) = (0usize, 0usize, 0usize);
    let mut unexplained = Vec::new();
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
        for m in whole.difference(&want).filter(|m| !streamed.contains(*m)) {
            if !ATTESTED.iter().any(|(f, t, _)| *f == file && t == m) {
                unexplained.push(format!("{file} {m}"));
            }
        }
    }
    println!("hits: streamed {hits_s}, whole slot {hits} of {n_ref}");
    assert!(
        unexplained.is_empty(),
        "decodes jt9 lacks that only the whole slot makes: {unexplained:?}"
    );
    assert!(
        hits >= MIN_HITS,
        "whole slot {hits} of {n_ref}, floor {MIN_HITS}"
    );
}
