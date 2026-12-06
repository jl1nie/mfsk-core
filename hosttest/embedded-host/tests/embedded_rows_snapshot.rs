// SPDX-License-Identifier: GPL-3.0-only
//! T3 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md`: the embedded FT8 flows' decodes, bit for bit, in the board's build on the host
//! (`fft-extern`, `fixed-point`, no `std` in `mfsk-core`), on the 22 recordings: the cells flow's two CoreS3 presets
//! (`CellsOptions::p0_window()`, `p1_late()`, at 8 kHz), the old S3 flow (`profile::s3_results`, 12 kHz, 30 candidates, OSD on),
//! and the library's public embedded entries `decode_block` (15 candidates) and `decode_block_low_mem` (4 bands, 30), on the
//! 8 kHz -> 12 kHz round trip `embedded_profile.rs` decodes.
//! The snapshot was taken **before** the plan's first change, so the plan's steps S1-S5 (the BP kind, the step and xsnr2 made values,
//! the feature split) must leave every row of it as it is.
//!
//! **Fails if** an embedded flow decodes anything differently (a decode more or less, or one bit of a frequency, DT or SNR). Seen to
//! fail once (2026-11-30): with the min-sum BP's `NMS_ALPHA` moved from 0.75 to 0.80, 881 rows became 880.
//!
//! `MFSK_SNAPSHOT_WRITE=1 cargo test -p embedded-host-hosttest --release --features fixed-point --test embedded_rows_snapshot` rewrites it.
#![cfg(feature = "fixed-point")]

#[path = "../../../mfsk-core/tests/common/snapshot.rs"]
mod snapshot;

use embedded_host_hosttest::{fft_shim, profile, resample::resample, wav};
use mfsk_core::__internal::ft8_low_mem::{LowMem, decode_block_low_mem};
use mfsk_core::engine::source::SliceSource;
use mfsk_core::ft8::decode::DecodeDepth;
use mfsk_core::ft8::decode_block::{
    CellsOptions, Ft8Rate, GatedSearch, decode_block, decode_block_cells_with,
};

const SNAPSHOT: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/tests/fixtures/embedded_rows_ft8.tsv"
);

#[test]
fn the_embedded_ft8_flows_decode_as_recorded() {
    let presets = [
        ("cells_p0_window", CellsOptions::p0_window()),
        // the label is the recorded fixture's (`embedded_rows_ft8.tsv`, from when this was `p0_late`)
        ("cells_p0_late", CellsOptions::p1_late()),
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
        // the library's public embedded entries the floors of `embedded_profile.rs` run: added during S1, whose first version moved
        // `decode_block`'s recall 131 -> 129 through this path (1 293 rows -> 1 291); these rows were written from 54086b9, before S1
        let slot_rt = resample(&slot8, 8_000, 12_000);
        let out = decode_block(
            &slot_rt,
            200.0,
            3000.0,
            profile::SYNC_MIN,
            DecodeDepth::EMBEDDED,
            15,
        );
        rows.extend(
            out.iter()
                .map(|r| snapshot::row("decode_block_15", &stem, r)),
        );
        let out = decode_block_low_mem(
            &mut SliceSource(&slot_rt),
            Ft8Rate::Hz12000,
            &GatedSearch::new(200.0, 3000.0, profile::SYNC_MIN, 30),
            profile::LOW_MEM_DEPTH,
            LowMem::new(4, 4),
        );
        rows.extend(out.iter().map(|r| snapshot::row("low_mem_30", &stem, r)));
    }
    // the planner came from the binary's `fft-extern` factory, as on the board (and not some other FFT)
    assert!(
        fft_shim::factory_calls() > 0,
        "the fft-extern factory was not used"
    );
    snapshot::check(SNAPSHOT, &rows);
}
