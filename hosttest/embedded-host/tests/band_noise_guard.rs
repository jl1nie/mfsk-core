// SPDX-License-Identifier: GPL-3.0-only
//! The precision guard of the band baseband decode (`band_bb`, `docs/notes/BAND_BB_P1_PATH.md`): slots of **noise only**
//! through the shipped three-pass configuration (30 candidates, subtraction on the baseband). `CLAUDE.md` section 4: a decode
//! strategy ships with its precision guard, and the phantom-prone code is the passes after the first.
//!
//! **It is not a zero.** Measured 2026-12-01 on 10 000 slots of white Gaussian noise: f32 21 decodes (0.21 % of the slots, one in about
//! 480), fixed-point 17; with three strong carriers in the slot 17 and 18. Every one of the 10 looked at is an **OSD** decode (the
//! OSD is the part that can say yes to noise: 174 bits, 91 of them parity-checked, a CRC of 14) of the **weakest** candidates, **in the first
//! pass** (not the subtraction's residue), at a sync score of 1.33-1.46 against the search's floor of 1.3, where the real OSD decodes of the 60
//! slots of the corpus start at 1.79 (99 of them; none below 1.6). The application filters (an OSD result under a sync of about 1.5 costs none of
//! the 99): this crate does not, and the shared candidate loop (`decode_from_basebands`) is `decode_block_low_mem`'s too.
//!
//! So the guard is a **regression ceiling**, not a claim: the noise is from a fixed seed, so the first `DEFAULT_SLOTS` slots have
//! exactly the phantoms below in each build, and a change that makes more (a lower floor, a different OSD gate, a changed
//! baseband) fails. A change that makes fewer asks for the constant to be lowered with it. `BAND_NOISE_SLOTS` runs another number of
//! slots (the 10 000 above) and only prints the count: the ceilings are for the default set.
//!
//! The noise is white Gaussian at the slot's 12 kHz length, from a fixed seed (reproducible, no clock); the decoder's own levels are relative
//! to the slot, so the amplitude is one cheap choice (`SIGMA`), and a second set with three strong carriers in it (what a band has
//! besides noise) is the other half.
//!
//! Run by package, f32 and `--features fixed-point`: `cargo test --release -p embedded-host-hosttest --test band_noise_guard`.

use embedded_host_hosttest::profile;

/// Standard deviation of the noise, in `i16` counts (real slots sit well above it after the radio's gain).
const SIGMA: f32 = 800.0;
/// The slot's length at 12 kHz: 15 s.
const SLOT_LEN: usize = 15 * 12_000;

/// A fixed-seed generator (xorshift64*) and Box-Muller: the same slots on every machine.
struct Noise(u64);
impl Noise {
    fn next_u32(&mut self) -> u32 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 32) as u32
    }
    fn unit(&mut self) -> f32 {
        (self.next_u32() as f32 + 1.0) / (u32::MAX as f32 + 2.0)
    }
    fn gaussian(&mut self) -> f32 {
        let (u, v) = (self.unit(), self.unit());
        (-2.0 * u.ln()).sqrt() * (core::f32::consts::TAU * v).cos()
    }
}

/// `carriers` strong unmodulated tones (what a band has besides noise: a birdie, a carrier of another service), 0 for none.
fn slot(seed: u64, carriers: usize) -> Vec<i16> {
    let mut g = Noise(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let tones: Vec<(f32, f32)> = (0..carriers)
        .map(|_| (300.0 + 2_400.0 * g.unit(), 4_000.0 + 4_000.0 * g.unit()))
        .collect();
    (0..SLOT_LEN)
        .map(|i| {
            let t = i as f32 / 12_000.0;
            let mut x = SIGMA * g.gaussian();
            for (f, a) in &tones {
                x += a * (core::f32::consts::TAU * f * t).sin();
            }
            x.clamp(-32_000.0, 32_000.0) as i16
        })
        .collect()
}

/// Slots of each set when `BAND_NOISE_SLOTS` is not set (about two minutes a set).
const DEFAULT_SLOTS: usize = 2000;
/// The phantoms of the first `DEFAULT_SLOTS` slots, measured: (noise only, with carriers). A ceiling: see the module doc.
#[cfg(not(feature = "fixed-point"))]
const CEILING: (usize, usize) = (5, 2);
#[cfg(feature = "fixed-point")]
const CEILING: (usize, usize) = (4, 2);

fn n_slots() -> usize {
    std::env::var("BAND_NOISE_SLOTS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(DEFAULT_SLOTS)
}

fn phantoms(carriers: usize, base_seed: u64) -> (usize, Vec<String>) {
    let n = n_slots();
    let mut found = Vec::new();
    for k in 0..n {
        let s = slot(base_seed + k as u64, carriers);
        let r = profile::run_slot_band_sic(&s, 30, 4, 4, 3);
        for (msg, _) in r.run.decodes {
            found.push(format!("slot {k}: {msg}"));
        }
    }
    println!("{n} slots, {carriers} carriers: {} decodes", found.len());
    (n, found)
}

fn check(carriers: usize, base_seed: u64, ceiling: usize, what: &str) {
    let (n, found) = phantoms(carriers, base_seed);
    if n == DEFAULT_SLOTS {
        assert!(
            found.len() <= ceiling,
            "{what}: {} phantoms in the first {n} slots, the measured ceiling is {ceiling}: {found:?}",
            found.len()
        );
    }
}

#[test]
fn noise_only_slots_stay_at_the_measured_phantom_rate() {
    check(0, 1, CEILING.0, "noise only");
}

#[test]
fn noise_with_strong_carriers_stays_at_the_measured_phantom_rate() {
    check(3, 1_000_000, CEILING.1, "noise with carriers");
}
