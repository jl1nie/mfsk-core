// SPDX-License-Identifier: GPL-3.0-only
//! T2 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md`: the cells flow's two CoreS3 presets (`CellsOptions::p0_window()`,
//! `p0_late()`) decode the 22 recordings **as the board's build does**, here in the host's `fft-rustfft` build: the text, the 77 bits, the pass and the rows
//! themselves equal; the float columns within `Tol::PLATFORM` (#579) since 2026-12-01 (CI's runner is the last bit of an SNR away from the machine that wrote the
//! rows, 1 ulp; `MFSK_SNAPSHOT_STRICT=1` makes it bit for bit again, and it is, on this host). The
//! reference is the `cells_*` rows of `hosttest/embedded-host/tests/fixtures/embedded_rows_ft8.tsv` (T3: `fft-extern`, the host shim's
//! 16-bit planner, `mfsk-core` without `std`), and the input is the same bits: the same WAVs through the same resampler
//! (`hosttest/embedded-host/src/resample.rs`, included as it is) and the same search (`embedded-host`'s `SYNC_MIN`, `GATE_KEEP`).
//!
//! **Fails if** a backend feature changes what the cells flow does. Failed until S4 (2026-11-30: 611 rows in the board's build,
//! 635 here): with `fft-rustfft` the staircase ran the blind-CQ AP step on every cells candidate that failed (`process_candidates.rs`
//! step 4), which the board does not; S4 made it `CellsOptions::ladder_ap`, off in every preset, and this passes since.
//! `scripts/pre-push-check.sh` runs it. Measured the same day with that rung switched off in a scratch build: the 611 rows
//! equal, bit for bit, although the builds also differ in `std` (glibc's `exp` / `ln` / `tanh` here, the `libm` crate there). That
//! holds on these 22 recordings on this host; another architecture is "equivalent" (tier B), not covered here.
#![cfg(all(feature = "cells-flow", feature = "fft-rustfft", feature = "ft8"))]

#[allow(dead_code)]
mod common;
#[path = "../../hosttest/embedded-host/src/resample.rs"]
mod resample;
#[path = "common/snapshot.rs"]
#[allow(dead_code)]
mod snapshot;

use mfsk_core::ft8::decode_block::{CellsOptions, Ft8Rate, GatedSearch, decode_block_cells_with};

/// `hosttest/embedded-host/src/profile.rs`'s `SYNC_MIN` and `GATE_KEEP`: the search the T3 rows were taken with.
const SYNC_MIN: f32 = 1.3;
const GATE_KEEP: usize = 30;

const REFERENCE: &str = include_str!("fixtures/ft8_lib_jt9_beta6.tsv");
const BOARD_ROWS: &str =
    include_str!("../../hosttest/embedded-host/tests/fixtures/embedded_rows_ft8.tsv");

#[test]
fn the_cells_flow_decodes_as_in_the_boards_build() {
    let mut stems: Vec<&str> = REFERENCE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .map(|l| l.split('\t').next().unwrap())
        .collect();
    stems.dedup();
    let presets = [
        ("cells_p0_window", CellsOptions::p0_window()),
        ("cells_p0_late", CellsOptions::p0_late()),
    ];
    let mut rows = Vec::new();
    for stem in &stems {
        let path = format!(
            "{}/../embedded-poc/assets/{stem}.wav",
            env!("CARGO_MANIFEST_DIR")
        );
        let slot12 = common::load_wav_i16(&path);
        let slot8 = resample::resample(&slot12, 12_000, 8_000);
        for (name, options) in &presets {
            let search = GatedSearch::new(200.0, 3000.0, SYNC_MIN, GATE_KEEP.max(options.max_cand));
            let out = decode_block_cells_with(&slot8, Ft8Rate::Hz8000, &search, options)
                .expect("the cells flow runs at 8 kHz");
            rows.extend(out.iter().map(|r| snapshot::row(name, stem, r)));
        }
    }
    let want: String = BOARD_ROWS
        .lines()
        .filter(|l| l.starts_with("cells_"))
        .map(|l| format!("{l}\n"))
        .collect();
    snapshot::compare(
        "the board build's cells rows (embedded_rows_ft8.tsv)",
        &want,
        &(rows.join("\n") + "\n"),
    );
}
