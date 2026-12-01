// SPDX-License-Identifier: GPL-3.0-only
//! Probe (not a test): the late path's decodes, every field as bits, so two builds of `ft8dec_sic` can be compared byte for byte.
//! `cargo run --release -p mfsk-core --features full,cells-flow,internal-testing --example sic_probe -- slot.wav... > out.txt`
#[cfg(feature = "cells-flow")]
use mfsk_core::engine::dsp::resample::resample_to_8k;
#[cfg(feature = "cells-flow")]
use mfsk_core::ft8::decode::DecodeDepth;
#[cfg(feature = "cells-flow")]
use mfsk_core::ft8::decode_block::{Ft8Rate, GatedSearch, decode_block_cells_sic};
#[cfg(feature = "cells-flow")]
use mfsk_core::msg::wsjt77::unpack77;

#[cfg(not(feature = "cells-flow"))]
fn main() {
    eprintln!("sic_probe needs the `cells-flow` feature");
}

#[cfg(feature = "cells-flow")]
fn main() {
    for path in std::env::args().skip(1) {
        let w = std::fs::read(&path).unwrap();
        let s: Vec<i16> = w[44..]
            .as_chunks::<2>()
            .0
            .iter()
            .take(180_000)
            .map(|b| i16::from_le_bytes(*b))
            .collect();
        let a = resample_to_8k(&s, 12_000);
        let depth = DecodeDepth {
            osd: true,
            ..DecodeDepth::EMBEDDED
        };
        let out = decode_block_cells_sic(
            &a,
            Ft8Rate::Hz8000,
            &GatedSearch::new(200.0, 3000.0, 1.3, 30),
            30,
            depth,
            2,
        )
        .unwrap();
        let name = std::path::Path::new(&path)
            .file_stem()
            .unwrap()
            .to_string_lossy()
            .to_string();
        for d in &out {
            println!(
                "{name} {} {:08x} {:08x} {:08x}",
                unpack77(d.message77()).unwrap_or_default(),
                d.freq_hz.to_bits(),
                d.dt_sec.to_bits(),
                d.snr_db.to_bits()
            );
        }
    }
}
