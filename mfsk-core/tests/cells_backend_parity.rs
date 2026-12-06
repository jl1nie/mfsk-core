// SPDX-License-Identifier: GPL-3.0-only
//! T2 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md`: the cells flow's two CoreS3 presets (`CellsOptions::p0_window()`,
//! `p1_late()`) decode the 22 recordings **as the board's build does**, here in the host's `fft-rustfft` build: the text, the 77 bits, the pass and the rows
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
//! equal, bit for bit on the machine they were recorded on (elsewhere the SNR is compared within 1e-3 dB and its mean gap within 1e-4 dB, see the end of the test), although the builds also differ in `std` (glibc's `exp` / `ln` / `tanh` here, the `libm` crate there). That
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
        // the label is the recorded fixture's (`embedded_rows_ft8.tsv`, from when this was `p0_late`)
        ("cells_p0_late", CellsOptions::p1_late()),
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
    // The reference is a committed file taken on another machine, so it is not bit for bit; but the limits are this flow's own,
    // not `Tol::PLATFORM`'s (0.1 dB, set from the f32 `decode_snapshot`, #579). Measured 2026-12-02 on Apple Silicon against the
    // 611 recorded rows: 548 equal, 63 differ in the last bits of the SNR only, max 1.9e-5 dB, mean +3.5e-7 dB (38 up, 25 down);
    // frequency and DT identical. So SNR gets 1e-3 dB (~50x), frequency and DT and the hard-error count none, and the mean SNR gap
    // is held to 1e-4 dB: a per-row limit cannot see a bias smaller than itself, and AWGN makes a bias the likelier fault than one
    // wild row. Text, 77 bits, pass and the row count stay exact. On a mismatch `compare` panics with the rows that differ.
    const TOL: snapshot::Tol = snapshot::Tol {
        freq_hz: 0.0,
        dt_sec: 0.0,
        snr_db: 1e-3,
        hard_errors: 0,
    };
    const MEAN_SNR_GAP_DB: f64 = 1e-4;
    let got = rows.join("\n") + "\n";
    let snr = |row: &str| {
        let c = row
            .split('\t')
            .nth(5)
            .and_then(|x| u32::from_str_radix(x, 16).ok());
        f64::from(f32::from_bits(c.expect("a nine-column row with an SNR")))
    };
    let n = want.lines().count().max(1) as f64;
    let mean_gap = want
        .lines()
        .zip(got.lines())
        .map(|(w, g)| snr(g) - snr(w))
        .sum::<f64>()
        / n;
    if !snapshot::rows_match_with(&want, &got, &TOL) || mean_gap.abs() > MEAN_SNR_GAP_DB {
        eprintln!("mean SNR gap {mean_gap:e} dB (limit {MEAN_SNR_GAP_DB:e})");
        snapshot::compare(
            "the board build's cells rows (embedded_rows_ft8.tsv)",
            &want,
            &got,
        );
    }
}
