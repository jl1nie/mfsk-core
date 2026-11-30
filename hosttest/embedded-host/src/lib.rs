// SPDX-License-Identifier: GPL-3.0-only
//! Host-side run of mfsk-core's embedded FT8 path, with the P1-class constraints (`docs/notes/PROFILES.md`).
//!
//! P1 is a Cortex-A9-class host: 8 kHz mono audio, about 320 KiB of RAM (an 80 KiB app window and a 240 KiB data region). The example
//! the numbers are taken from is icap-sdk's app model (`apps/q65/README.md` there); **this crate does not depend on that SDK and was never
//! run on that hardware**. It does **not** run on a radio: it runs the embedded decode path (`decode_block`, the
//! `not(fft-rustfft)` body) on a host under the same input rate and a heap meter, so that recall,
//! phantoms, peak heap and time can be measured without hardware, against the same 22 real recordings and
//! `jt9` reference that tier B uses (`mfsk-core/tests/ft8_real_recordings_vs_jt9.rs`).
//!
//! Run it with `cargo run --release -p embedded-host-hosttest --bin embedded-profile`. Run it **by package**: a
//! workspace-wide build unifies `fft-rustfft` into mfsk-core, which switches `decode_block` to the host
//! driver; [`fft_shim::factory_calls`] lets a run notice that (the test asserts it).

pub mod fft_shim;
pub mod heap;
pub mod profile;
pub mod resample;
pub mod wav;

#[global_allocator]
static ALLOC: heap::Meter = heap::Meter;
