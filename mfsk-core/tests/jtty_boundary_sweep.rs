// SPDX-License-Identifier: GPL-3.0-only
//! The port's side of `scripts/jttysim/boundary_sweep.sh` (WSJT-X v3.3.0-beta11's fixed search channels; #767 A3): `#[ignore]`d, run by hand.
//!
//! `JTTY_SWEEP_DIR` holds `f<carrier>/*.wav` (the script's recordings: `CQ K1ABC CQ`, -16 dB, ten noise realisations per carrier). For `ftol` 50 and 1000 (`rjtty 4.6 0 384 1500 <ftol>`) it prints,
//! per carrier, how many recordings decode `CQ K1ABC CQ`, in the script's format, so the two lists can be compared. Keep the recordings out of the repository: they are made by `sjtty`.

#![cfg(all(feature = "jtty", any(feature = "fft-rustfft", feature = "fft-extern")))]

#[allow(dead_code)]
mod common;

use mfsk_core::jtty::rx::{Params, Receiver};
use mfsk_core::jtty::source::render_message;

#[test]
#[ignore = "reads the recordings boundary_sweep.sh makes (JTTY_SWEEP_DIR)"]
fn sweep() {
    let dir = std::path::PathBuf::from(std::env::var("JTTY_SWEEP_DIR").expect("JTTY_SWEEP_DIR"));
    let mut carriers: Vec<u32> = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(|e| {
            e.ok()?
                .file_name()
                .to_str()?
                .strip_prefix('f')?
                .parse()
                .ok()
        })
        .collect();
    carriers.sort_unstable();
    let rx = Receiver::new();
    for ftol in [50.0f32, 1000.0] {
        let (mut total, mut line) = (0, String::new());
        for &c in &carriers {
            let mut wavs: Vec<_> = std::fs::read_dir(dir.join(format!("f{c}")))
                .unwrap()
                .map(|e| e.unwrap().path())
                .filter(|p| p.extension().is_some_and(|x| x == "wav"))
                .collect();
            wavs.sort();
            let mut n = 0;
            for w in &wavs {
                let audio = common::load_wav_i16(w);
                let mut p = Params::default();
                p.ftol_hz = ftol;
                let hit = rx
                    .scan(&audio, &p)
                    .iter()
                    .any(|f| render_message(std::slice::from_ref(&f.atom)).contains("CQ K1ABC CQ"));
                n += usize::from(hit);
            }
            total += n;
            line += &format!(" {c}:{n}");
        }
        println!("SWEEP ftol={ftol} port total={total} |{line}");
    }
}
