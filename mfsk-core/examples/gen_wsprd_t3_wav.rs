// SPDX-License-Identifier: GPL-3.0-only
//! Write the synthetic Type 3 recording of `tests/common/wspr_t3.rs` as a WAV, for
//! `scripts/wsprd/gen_fixtures.sh` to run `wsprd` on:
//!
//! ```text
//! cargo run --release --example gen_wsprd_t3_wav --features full,internal-testing -- 250101_0000.wav
//! ```

#[allow(dead_code)]
#[path = "../tests/common/wspr_t3.rs"]
mod wspr_t3;

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: gen_wsprd_t3_wav <out.wav> [far | fade <seed> <amplitude>]");
    let kind = std::env::args().nth(2);
    let samples = match kind.as_deref() {
        Some("far") => wspr_t3::build_far(),
        // `fade <seed> <amplitude>`: `wspr_t3::build_fade`
        Some("fade") => {
            let seed = std::env::args()
                .nth(3)
                .expect("seed")
                .parse()
                .expect("seed");
            let amp = std::env::args()
                .nth(4)
                .expect("amplitude")
                .parse()
                .expect("amplitude");
            wspr_t3::build_fade(seed, amp)
        }
        _ => wspr_t3::build(),
    };
    std::fs::write(&path, wspr_t3::wav_bytes(&samples)).expect("write");
}
