// SPDX-License-Identifier: GPL-3.0-only
//! The boards' low-memory decode (`decode_block_low_mem`, `old-s3-flow`, deprecated) against `jt9`'s references, with the fine sync of `ft8b.f90` ported step by step
//! (#780; `docs/notes/FT8_REPLY_TIMELINE.md` section 7.4).
//!
//! ```text
//! cargo run --release -p mfsk-core --features full,internal-testing --example block_sweep -- <plain|np2|np2redown> <keep> slot.wav...
//! ```
//!
//! `slot.wav` is a 12 kHz mono 16-bit slot with `slot.ref` beside it (one reference message a line, hash-blind compare). `keep` is the number of candidates
//! decoded (the boards': 30). stdout: `S <slot> <decodes> <hits of the reference> <ms>` a slot and `T <slots> <reference> <hits> <extras> <ms>`.
use std::time::Instant;

use mfsk_core::__internal::ft8_low_mem::{FineMode, LowMem, decode_block_low_mem};
use mfsk_core::engine::source::SliceSource;
use mfsk_core::ft8::decode::DecodeDepth;
use mfsk_core::ft8::decode_block::{Ft8Rate, GatedSearch};

fn load(path: &str) -> Vec<i16> {
    let w = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    assert!(w.len() > 44 && &w[..4] == b"RIFF", "{path}: not a WAV");
    w[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .take(180_000)
        .map(|b| i16::from_le_bytes(*b))
        .collect()
}

/// `<...>` and `<CALL>` read as `<...>`: a hashed call is what the decoder has learned, not what was sent.
fn blind(msg: &str) -> String {
    let (mut out, mut inside) = (String::new(), false);
    for c in msg.split_whitespace().collect::<Vec<_>>().join(" ").chars() {
        match (c, inside) {
            ('<', false) => {
                inside = true;
                out.push_str("<...>");
            }
            ('>', true) => inside = false,
            (_, true) => {}
            (_, false) => out.push(c),
        }
    }
    out
}

fn main() {
    let mut args = std::env::args().skip(1);
    let fine = match args.next().as_deref() {
        Some("plain") => FineMode::Plain,
        Some("np2") => FineMode::Np2,
        Some("np2redown") => FineMode::Np2Redown,
        other => panic!("variant: plain | np2 | np2redown, not {other:?}"),
    };
    let keep: usize = args.next().and_then(|a| a.parse().ok()).expect("keep");
    let search = GatedSearch::new(200.0, 3000.0, 1.3, keep);
    let (mut n_ref, mut n_hit, mut n_extra, mut n_slot, mut total_ms) =
        (0usize, 0usize, 0usize, 0usize, 0.0f64);
    for path in args {
        let slot = std::path::Path::new(&path)
            .file_stem()
            .unwrap()
            .to_string_lossy()
            .to_string();
        let want: Vec<String> = std::fs::read_to_string(path.replace(".wav", ".ref"))
            .unwrap_or_default()
            .lines()
            .filter(|l| !l.trim().is_empty())
            .map(blind)
            .collect();
        let a = load(&path);
        let t = Instant::now();
        let rows = decode_block_low_mem(
            &mut SliceSource(&a),
            Ft8Rate::Hz12000,
            &search,
            DecodeDepth::EMBEDDED,
            LowMem::default().with_fine(fine),
        );
        let ms = t.elapsed().as_secs_f64() * 1e3;
        let got: Vec<String> = rows
            .iter()
            .map(|r| blind(&mfsk_core::msg::wsjt77::unpack77(r.message77()).unwrap_or_default()))
            .collect();
        let hits = want.iter().filter(|w| got.contains(w)).count();
        let extra = got.iter().filter(|g| !want.contains(g)).count();
        println!("S {slot} {} {hits} {ms:.0}", got.len());
        n_ref += want.len();
        n_hit += hits;
        n_extra += extra;
        n_slot += 1;
        total_ms += ms;
    }
    println!("T {n_slot} {n_ref} {n_hit} {n_extra} {total_ms:.0}");
}
