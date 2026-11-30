// SPDX-License-Identifier: GPL-3.0-only
//! T3 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md`: the embedded FT8 flows' decodes, bit for bit, in the board's build on the host
//! (`fft-extern`, `fixed-point`, no `std` in `mfsk-core`), on the 22 recordings: the cells flow's two CoreS3 presets
//! (`CellsOptions::p0_window()`, `p0_late()`, at 8 kHz) and the old S3 flow (`profile::s3_results`, 12 kHz, 30 candidates, OSD on).
//! The snapshot was taken **before** the plan's first change, so the plan's steps S1-S5 (the BP kind, the step and xsnr2 made values,
//! the feature split) must leave every row of it as it is.
//!
//! **Fails if** an embedded flow decodes anything differently (a decode more or less, or one bit of a frequency, DT or SNR). Seen to
//! fail once (2026-11-30): with the min-sum BP's `NMS_ALPHA` moved from 0.75 to 0.80, 881 rows became 880.
//!
//! `MFSK_SNAPSHOT_WRITE=1 cargo test -p icap-app-hosttest --release --features fixed-point --test embedded_rows_snapshot` rewrites it.
#![cfg(feature = "fixed-point")]

#[path = "../../../mfsk-core/tests/common/snapshot.rs"]
mod snapshot;

use icap_app_hosttest::{fft_shim, profile, resample::resample, wav};
use mfsk_core::ft8::decode_block::{CellsOptions, Ft8Rate, GatedSearch, decode_block_cells_with};

const SNAPSHOT: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/tests/fixtures/embedded_rows_ft8.tsv"
);

#[test]
fn the_embedded_ft8_flows_decode_as_recorded() {
    let presets = [
        ("cells_p0_window", CellsOptions::p0_window()),
        ("cells_p0_late", CellsOptions::p0_late()),
    ];
    let mut rows = Vec::new();
    for stem in profile::stems() {
        let slot12 = wav::load_i16(profile::asset_path(&stem));
        let slot8 = resample(&slot12, 12_000, 8_000);
        for (name, options) in &presets {
            let search = GatedSearch::new(
                200.0,
                3000.0,
                profile::SYNC_MIN,
                profile::GATE_KEEP.max(options.max_cand),
            );
            let out = decode_block_cells_with(&slot8, Ft8Rate::Hz8000, &search, options)
                .expect("the cells flow runs at 8 kHz");
            rows.extend(out.iter().map(|r| snapshot::row(name, &stem, r)));
        }
        let out = profile::s3_results(&slot12, Ft8Rate::Hz12000, 30, true);
        rows.extend(out.iter().map(|r| snapshot::row("old_s3_30", &stem, r)));
    }
    // the planner came from the binary's `fft-extern` factory, as on the board (and not some other FFT)
    assert!(
        fft_shim::factory_calls() > 0,
        "the fft-extern factory was not used"
    );
    snapshot::check(SNAPSHOT, &rows);
}
