// SPDX-License-Identifier: GPL-3.0-only
//! `embedded-inject <slot.wav> <out.wav> "<message>" <freq_hz> <dt_s> <amplitude>`: one FT8 message synthesised and added to a 12 kHz slot, for a
//! bench on a baked band that has no message to the call under test (the CoreS3 sim feed, `MFSK_CORES3_SIM_WAV`: `docs/notes/ACTIVATION_AP_DESIGN.md`
//! section 6). The message is packed as `embedded-poc/rp2350-pico`'s `PICO_INJECT` does (a hashed first call, `<K1JT/2> W9ABC RR73`, goes through
//! `pack77_message`); it starts `(dt + 0.5)` s into the slot, as an FT8 transmission does. The WAV keeps the input's 44-byte header.
use embedded_host_hosttest::wav;
use mfsk_core::msg::wsjt77::{Pack77Options, pack77_message};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    if a.len() != 6 {
        eprintln!(
            "usage: embedded-inject <slot.wav> <out.wav> \"<message>\" <freq_hz> <dt_s> <amplitude>"
        );
        std::process::exit(2);
    }
    let (src, dst, text) = (&a[0], &a[1], &a[2]);
    let (freq, dt, amp): (f32, f32, i16) = (
        a[3].parse().expect("freq"),
        a[4].parse().expect("dt"),
        a[5].parse().expect("amplitude"),
    );
    let mut x = wav::load_i16(src);
    let bits = pack77_message(text, &Pack77Options::new())
        .unwrap_or_else(|e| panic!("{text:?} does not pack: {e:?}"))
        .bits;
    let tones = mfsk_core::engine::tx::message_to_tones::<mfsk_core::ft8::Ft8>(&bits);
    let pcm =
        mfsk_core::engine::tx::synthesize_i16::<mfsk_core::ft8::Ft8>(&tones, 12_000, freq, amp);
    let start = ((dt + 0.5) * 12_000.0) as usize;
    for (d, &p) in x[start..].iter_mut().zip(pcm.iter()) {
        *d = d.saturating_add(p);
    }
    let head = std::fs::read(src).expect("read");
    let mut out = head[..44].to_vec();
    out.extend(x.iter().flat_map(|s| s.to_le_bytes()));
    std::fs::write(dst, &out).expect("write");
    eprintln!(
        "{src} + {text:?} at {freq} Hz, dt {dt}, amplitude {amp} -> {dst} ({} samples)",
        x.len()
    );
}
