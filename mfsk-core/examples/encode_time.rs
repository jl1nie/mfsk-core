// SPDX-License-Identifier: GPL-3.0-only
//! What the reply costs before its audio can start: **E** of `docs/notes/FT8_REPLY_TIMELINE.md` section 4 (pack, LDPC, GFSK synthesis), measured, not estimated.
//!
//! ```text
//! cargo run --release -p mfsk-core --features full,internal-testing --example encode_time -- [repeats]
//! ```
//!
//! Pieces (the last two are the stream: the encode and the first 20 ms chunk, which is all that lies on the critical path, and the other chunks, made while the audio plays), each over `repeats` runs (default 1 000) of the replies a QSO sends: `encode` (pack + LDPC: the 79 tones), the waveform from them at 12 kHz and at 48 kHz mono 16-bit (what a
//! USB audio class output takes), and the three together. stdout: `E <piece> <median_us> <p90_us> <max_us>`. The output chain (the audio buffer, the rig's PTT / VOX turnaround: **L**) is not
//! here: it is the rig's, measured per rig.
use std::time::Instant;

use mfsk_core::Ft8;
use mfsk_core::encoder::encode;
use mfsk_core::engine::tx::{synthesize_i16, synthesize_i16_stream};
use mfsk_core::registry::Mode;

fn stats(mut v: Vec<f64>) -> (f64, f64, f64) {
    v.sort_by(|a, b| a.total_cmp(b));
    let n = v.len();
    (v[n / 2], v[(n * 9 / 10).min(n - 1)], v[n - 1])
}

fn tx_tones(tx: &mfsk_core::encoder::Encoded) -> &[u8] {
    tx.tones()
}

fn main() {
    let repeats: usize = std::env::args()
        .nth(1)
        .and_then(|a| a.parse().ok())
        .unwrap_or(1000);
    // the replies of a QSO: a report, a roger report, RR73, a grid
    let texts = [
        "JA1ABC JL1NIE -10",
        "JA1ABC JL1NIE R-10",
        "JA1ABC JL1NIE RR73",
        "JA1ABC JL1NIE PM95",
    ];
    let mut tones_us = Vec::new();
    let mut s12_us = Vec::new();
    let mut s48_us = Vec::new();
    let mut all_us = Vec::new();
    let mut first_us = Vec::new();
    let mut rest_us = Vec::new();
    for i in 0..repeats {
        let text = texts[i % texts.len()];
        let t = Instant::now();
        let tx = encode(Mode::Ft8, text).expect("encodable");
        let a = t.elapsed().as_secs_f64() * 1e6;
        let t = Instant::now();
        let w12 = synthesize_i16::<Ft8>(tx.tones(), 12_000, 1500.0, 20_000);
        let b = t.elapsed().as_secs_f64() * 1e6;
        let t = Instant::now();
        let w48 = synthesize_i16::<Ft8>(tx.tones(), 48_000, 1500.0, 20_000);
        let c = t.elapsed().as_secs_f64() * 1e6;
        std::hint::black_box((&w12, &w48));
        // the stream: what lies between the decision and the first sample is the encode and the first chunk (20 ms of audio, 960 samples at 48 kHz); the rest is made while it plays
        let t = Instant::now();
        let mut tx =
            synthesize_i16_stream::<Ft8>(tx_tones(&tx), 48_000, 1500.0, 20_000).expect("GFSK");
        let mut chunk = [0i16; 960];
        tx.fill(&mut chunk);
        let d = t.elapsed().as_secs_f64() * 1e6;
        let t = Instant::now();
        while tx.remaining() > 0 {
            tx.fill(&mut chunk);
        }
        std::hint::black_box(&chunk);
        let e = t.elapsed().as_secs_f64() * 1e6;
        if i == 0 {
            println!(
                "E STREAM_first_call_of_the_process_(builds_the_pulse_table) {:.0}",
                a + d
            );
        }
        first_us.push(a + d);
        rest_us.push(e);
        tones_us.push(a);
        s12_us.push(b);
        s48_us.push(c);
        all_us.push(a + c);
    }
    for (name, v) in [
        ("encode (pack + LDPC)", tones_us),
        ("synthesize 12 kHz", s12_us),
        ("synthesize 48 kHz", s48_us),
        ("encode + synthesize 48 kHz", all_us),
        ("STREAM encode + first 20 ms chunk (48 kHz)", first_us),
        ("STREAM the other chunks (while it plays)", rest_us),
    ] {
        let (m, p, x) = stats(v);
        println!("E {} {m:.0} {p:.0} {x:.0}", name.replace(' ', "_"));
    }
}
