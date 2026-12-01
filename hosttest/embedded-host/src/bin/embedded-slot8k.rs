// SPDX-License-Identifier: GPL-3.0-only
//! `embedded-slot8k <slot.wav> <out.raw>`: one 12 kHz slot resampled to 8 kHz exactly as `embedded-p0` does, written as raw little-endian `i16`
//! (a firmware embeds it with `include_bytes!`: `embedded-poc/rp2350-qemu`).
use embedded_host_hosttest::{resample::resample, wav};

fn main() {
    let mut a = std::env::args().skip(1);
    let (src, dst) = (a.next().expect("slot.wav"), a.next().expect("out.raw"));
    let x = resample(&wav::load_i16(&src), 12_000, 8_000);
    let bytes: Vec<u8> = x.iter().flat_map(|s| s.to_le_bytes()).collect();
    std::fs::write(&dst, &bytes).expect("write");
    eprintln!(
        "{src}: {} samples at 8 kHz -> {dst} ({} bytes)",
        x.len(),
        bytes.len()
    );
}
