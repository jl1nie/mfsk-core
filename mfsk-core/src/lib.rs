//! # mfsk-core
//!
//! Pure-Rust library for **WSJT-family digital amateur-radio modes**:
//! FT8, FT4, FST4 (five T/R periods), WSPR, JT9, JT65, Q65 (ten
//! sub-modes, Q65-15A‥300A), MSK144 and JTTY, plus the experimental
//! `uvpacket` mode. Decode, encode, and synthesis in a single crate.
//!
//! ## Where to start
//!
//! The public surface is wide on purpose: an application and a new protocol
//! use the same crate. Three tiers say where to look (`docs/reference/LIBRARY.md`
//! §4 has the module tree marked the same way):
//!
//! | tier | for | start at |
//! |---|---|---|
//! | **application** | receive, decode, transmit | [`prelude`] (`use mfsk_core::prelude::*;`), [`decoder`] (`Decoder<P>`, `AnyDecoder`), [`encoder`] (`encode`), [`iq`] (wideband IQ in), [`slotgrid`], [`registry`], [`msg`] codecs; the protocol ZSTs at the root; [`msk144`] and [`jtty`] through their own modules |
//! | **protocol building** | a new mode | the root traits ([`ModulationParams`], [`FrameLayout`], [`Protocol`], [`FecCodec`], [`MessageCodec`], [`SyncFrontEnd`]), `decoder::Decodable`, [`engine::tx`], [`fec`] |
//! | **building blocks** | replace a stage, embedded | `engine::{dsp, sync, sync2d, llr, equalize, spectrogram, search, …}` and each protocol's internals (`ft8::decode_block`, `*::search`, `*::ddc`, `*::rx`) |
//!
//! ## Why this exists
//!
//! [WSJT-X](https://sourceforge.net/projects/wsjt/) is the reference
//! implementation of these modes and will stay that way — it is
//! battle-tested on the desktop, heavily optimised, and the source of
//! truth for every protocol constant you will find in this crate. But
//! it is also a mixed Fortran / C / Qt application built around a
//! specific desktop workflow. That makes it a poor fit whenever you
//! want to run the decoders *somewhere else*:
//!
//! - in a **browser** as a WASM PWA (the original driver for this
//!   library — a waterfall + sniper-mode decoder that runs in Chrome
//!   / Safari without an install step),
//! - on **Android or iOS** for portable operation, where linking a
//!   Fortran runtime is a non-starter,
//! - in a **headless Rust application** (skimmer, monitoring station,
//!   remote SDR front end) that wants async I/O and safe memory
//!   handling,
//! - on a **handheld embedded controller** like
//!   [`embedded-poc/m5stack-s3-app`](https://github.com/jl1nie/mfsk-core/tree/main/embedded-poc/m5stack-s3-app)
//!   — a working M5StickS3 FT8 controller (LCD UI, BLE CI-V to
//!   IC-705, acoustic mic capture, QSO FSM) running this library on
//!   Xtensa LX7 + esp-dsp + the Goertzel per-symbol DFT, decoding
//!   real on-air signals in ~1.2 s post-SlotEnd; see
//!   [`docs/reference/MANUAL_M5STICKS3.md`](https://github.com/jl1nie/mfsk-core/blob/main/docs/reference/MANUAL_M5STICKS3.md)
//!   for build / flash / operation,
//! - or as the core of a **new protocol experiment** that reuses FT8's
//!   LDPC and sync machinery for a different modulation / FEC /
//!   message recipe.
//!
//! Measured (`wc -l`, excluding the experimental uvpacket example,
//! 2026-08-14): about a third of `src/` (18.7k / 58.9k lines) is
//! generic over `P: Protocol` — the LDPC BP/OSD kernel, the
//! `wsjt77`/`jt72` message codecs, FFT/resample/GFSK DSP. The rest is
//! protocol-specific by necessity (different FEC math — LDPC /
//! convolutional Fano / Reed-Solomon / QRA over GF(64) — and different
//! message widths, 77- / 72- / 50-bit) or by how far each protocol has
//! migrated onto the shared decode pipeline so far — currently FT4
//! and FST4; see `docs/reference/LIBRARY.md` §3.1 for the per-protocol
//! breakdown this paragraph is kept in sync with. In the Fortran
//! codebase the *possible* commonality is expressed by copy-and-paste
//! between per-mode source files; here it is expressed by a small set
//! of traits.
//!
//! ## The abstraction
//!
//! A protocol in this crate is a **zero-sized type** (e.g. [`Ft8`])
//! that implements four traits:
//!
//! - [`ModulationParams`] — tone count, symbol rate, Gray map, GFSK
//!   shaping constants.
//! - [`FrameLayout`] — total symbols, sync / data symbol counts, slot
//!   length, sync-block layout.
//! - [`Protocol`] — the top-level trait, tying the above together
//!   with two associated types: [`Protocol::Fec`] (implementing
//!   [`FecCodec`]) and [`Protocol::Msg`] (implementing
//!   [`MessageCodec`]).
//!
//! Because everything is expressed as `const` associated items + ZSTs,
//! the generic pipeline code — `coarse_sync::<P>`, `decode_frame::<P>`,
//! the LDPC inner loop — is **monomorphised per protocol**. LLVM sees
//! a fully specialised function for each `P`, inlines the constants,
//! and autovectorises the hot loops **on native targets, where SIMD is
//! enabled by default**. The generated machine code is byte-identical
//! to a hand-written per-protocol decoder; the only thing the
//! abstraction costs is longer compile times. On
//! `wasm32-unknown-unknown` this autovectorization requires an
//! explicit `+simd128` build flag — see "WebAssembly builds" below.
//!
//! This pays off most clearly when you add a new protocol. FST4-60A
//! joined the library post-hoc without touching any of the shared
//! sync / DSP / FEC code — the entire implementation is the trait
//! impl block on a single ZST plus a ~50-element Costas pattern
//! table. Similarly, swapping an LDPC codec between two LDPC modes or
//! exposing the same 77-bit message layer to FT8, FT4, and FST4 are
//! one-line changes, not cross-cutting refactors.
//!
//! ## Why Rust
//!
//! - **Safety**: bit-level FEC routines (LDPC belief propagation,
//!   Karn's Berlekamp-Massey + Forney for RS, Fano sequential
//!   decoding) are textbook index-heavy code. Writing them in safe
//!   Rust eliminates an entire class of memory-corruption bugs that
//!   Fortran / C ports have historically hidden.
//! - **Generics + trait bounds**: describing a protocol family as
//!   data + traits is natural. The equivalent in C++ would be template
//!   metaprogramming with subtler error messages; in Fortran, it
//!   simply isn't on offer.
//! - **Targets**: the same code compiles to `wasm32-unknown-unknown`
//!   (WASM SIMD 128-bit via `rustfft`, requires `+simd128` — see
//!   "WebAssembly builds" below), to Android `arm64-v8a` via
//!   the NDK (NEON SIMD), and to any `x86_64-*-unknown` host for
//!   servers — from a single source tree.
//! - **Ecosystem**: `rustfft`, `num-complex`, `crc`, `rayon` are
//!   plug-and-play, so the crate's dependency graph is small and
//!   reviewable.
//!
//! ## WebAssembly builds
//!
//! `wasm32-unknown-unknown` ships with no SIMD by default (unlike
//! x86_64/aarch64 hosts). Since this crate has zero hand-written SIMD
//! by design, every hot loop — plus `rustfft`'s own wasm-SIMD
//! butterfly kernels — depends on LLVM's autovectorizer, which only
//! emits `v128` code on wasm32 when `+simd128` is explicitly enabled.
//! Add to your consuming project's `.cargo/config.toml`:
//!
//! ```toml
//! [target.wasm32-unknown-unknown]
//! rustflags = ["-C", "target-feature=+simd128"]
//! ```
//!
//! Measured ~19-20% FT8 decode speedup from this flag alone; see the
//! README's "Building for WebAssembly" section and
//! `docs/notes/BENCHMARKS.md` for the full numbers and methodology.
//!
//! ## Relationship to WSJT-X
//!
//! Every algorithm in this crate is derived from WSJT-X (Joe Taylor
//! K1JT et al.). Source files cite the corresponding upstream file
//! they port (`lib/ft8/…`, `lib/ft4/…`, `lib/fst4/…`, `lib/wsprd/…`,
//! `lib/jt65_*.f90`, `lib/jt9_*.f90`, `lib/packjt.f90`, etc.).
//! Licensed GPL-3.0-only (GPL version 3), matching upstream WSJT-X.
//!
//! `mfsk-core` is **not** a replacement for WSJT-X. The goal is to
//! broaden the set of platforms and applications that can host WSJT
//! decoding — WSJT-X on the desktop, `mfsk-core` everywhere else.
//!
//! ## Module layout
//!
//! - [`engine`] — protocol traits, DSP (resample / downsample / GFSK /
//!   subtract), sync, LLR, equaliser, pipeline driver.
//! - [`fec`] — LDPC(174, 91), LDPC(240, 101), convolutional r=½ K=32
//!   Fano, Reed-Solomon(63, 12) over GF(2⁶), and the QRA(15, 65)
//!   over GF(2⁶) Q-ary RA codec used by Q65 (belief-propagation
//!   decoder via Walsh-Hadamard messages).
//! - [`msg`] — 77-bit WSJT, 72-bit JT, 50-bit WSPR and Q65 message
//!   codecs + callsign hash table.
//! - [`decoder`] / [`encoder`] / [`prelude`] — the application layer: one
//!   [`decoder::Decoder`] per mode (or [`decoder::AnyDecoder`] over [`Mode`]),
//!   [`encoder::encode`] for transmit, and the glob import of both.
//! - [`ft8`] / [`ft4`] / [`fst4`] / [`wspr`] / [`jt9`] / [`jt65`] /
//!   [`q65`] / [`uvpacket`] — per-protocol ZSTs, decoders and
//!   synthesisers. Each is gated behind a feature of the same name.
//! - [`msk144`] / [`jtty`] — MSK144 (meteor scatter, sliding-window
//!   `decode_slot`) and JTTY (a non-slotted 4-GFSK mode with a streaming
//!   receiver). Neither is a slotted FSK mode, so **neither implements
//!   [`Protocol`] and neither appears in [`PROTOCOLS`]**; each has its own
//!   top-level driver and feature of the same name.
//!
//! ## Feature flags
//!
//! | Feature       | Default? | What it enables                              |
//! |---------------|----------|----------------------------------------------|
//! | `ft8`         | yes      | FT8 (15 s, 8-GFSK, LDPC(174,91))             |
//! | `ft4`         | yes      | FT4 (7.5 s, 4-GFSK, LDPC(174,91))            |
//! | `fst4`        |          | FST4-60A (60 s, 4-GFSK, LDPC(240,101))       |
//! | `wspr`        |          | WSPR (120 s, 4-FSK, conv r=½ K=32 + Fano)    |
//! | `jt9`         |          | JT9 (60 s, 9-FSK, conv r=½ K=32 + Fano)      |
//! | `jt65`        |          | JT65 (60 s, 65-FSK, RS(63,12))               |
//! | `q65`         |          | Q65-15A‥300A, ten sub-modes (65-FSK, QRA(15,65) GF(64)) |
//! | `msk144`      |          | MSK144 (LDPC(128,90), burst-scan sliding window; outside `Protocol`) |
//! | `jtty`        |          | JTTY (4-GFSK, 1.888 s frames, tail-biting conv. code; outside `Protocol`; source / CRC / tbcc / tx / pack are FFT-free, the receiver needs an FFT feature) |
//! | `uvpacket`    |          | Experimental packet mode (four ZSTs; pulls in `fst4` and `std`) |
//! | `packet-bytes`|          | Raw-bytes message codec (`msg::packet_bytes`) |
//! | `serde`       |          | `Serialize` / `Deserialize` on `msg::decoded::Decoded` and `ProtocolId` |
//! | `full`        |          | Every protocol above (incl. `msk144`, `jtty`, `uvpacket`) + `packet-bytes` + `serde` + `parallel` + `fft-rustfft` |
//! | `parallel`    | yes      | Rayon-parallel candidate processing          |
//! | `fft-rustfft` | yes      | Default host FFT backend (`rustfft`, requires `std`) |
//! | `fft-extern`  |          | Pluggable FFT trait — caller binary supplies an `FftPlanner` impl |
//! | `fixed-point` |          | Embedded integer pipeline: u16 spec + i16 DFT + Q11i16 LLR + integer NMS BP |
//! | `profile-coarse` |       | Always-on coarse_sync sub-stage profiling               |
//! | `instrument`  |          | Process-global counters in `wspr::instrument` / `fec::conv::fano::instrument` (not in `full`) |
//!
//! ## Runtime registry
//!
//! [`PROTOCOLS`] is a `&'static [ProtocolMeta]` listing every
//! `Protocol` impl wired into the current build. Each entry carries
//! the protocol's id, display name, and every constant the trait
//! surface exposes (modulation / frame / FEC / message). Use it
//! when a UI layer or FFI bridge needs to enumerate "what does this
//! build support?" without hardcoding its own list:
//!
//! ```
//! # use mfsk_core::PROTOCOLS;
//! for p in PROTOCOLS {
//!     println!("{}: {} tones × {} bits, {} s slot",
//!              p.name, p.ntones, p.bits_per_symbol, p.t_slot_s);
//! }
//! ```
//!
//! [`by_id`] / [`by_name`] / [`for_protocol_id`] cover the common
//! lookup patterns. All ten Q65 sub-modes (Q65-15A, -30A, -60A‥E,
//! -120D/E, -300A)
//! appear as distinct registry entries because their NSPS and tone
//! spacing differ; they share `ProtocolId::Q65` because the FFI
//! protocol tag is family-level.
//!
//! ## Trait surface verification
//!
//! `tests/protocol_invariants.rs` runs a single generic
//! `assert_protocol_invariants::<P: Protocol>` over every wired ZST
//! (24 in all: 20 WSJT-family — FT8, FT4, the five FST4 sub-modes, WSPR,
//! JT9, JT65 and the ten Q65 sub-modes — plus `uvpacket`'s four, which
//! need `--features uvpacket`).
//! It pins ~25 trait-level invariants split across three layers:
//! modulation (`2^BITS_PER_SYMBOL ≤ NTONES`, `SYMBOL_DT × 12000 ==
//! NSPS`, GRAY_MAP coverage and uniqueness, GFSK / tone-spacing
//! positivity), frame layout (`N_SYMBOLS == N_DATA + N_SYNC`, sync
//! pattern in-range, `T_SLOT_S > 0`), and codec consistency
//! (`FecCodec::K ≥ MessageCodec::PAYLOAD_BITS`, `FecCodec::N ≤
//! N_DATA × BITS_PER_SYMBOL`). Adding a new `Protocol` impl is a
//! one-line registry edit + a one-line test invocation; the same
//! generic body proves the new ZST's constants are internally
//! consistent without any per-protocol glue. Drift between trait
//! doc and implementation is caught mechanically — the work that
//! landed Q65 surfaced one such discrepancy in `GRAY_MAP` and fixed
//! it in the same pass.
//!
//! The default features (`ft8`, `ft4`) only exercise the two default
//! protocols; run `cargo test --features full` (or enable a specific
//! protocol feature) to cover the rest. The registry size and
//! `ProtocolId` uniqueness checks adapt to whatever feature
//! combination is active.
//!
//! ## Library stack
//!
//! ```text
//!          ┌─────────────────────────────────────────────────────┐
//!          │      ft8   ft4   fst4   wspr   jt9   jt65   …       │  per-protocol ZSTs
//!          │        (each implements Protocol + FrameLayout)      │  (feature-gated)
//!          └─────────────┬─────────────────┬─────────────────────┘
//!                        │                 │
//!               ┌────────▼────────┐  ┌─────▼──────┐
//!               │       msg       │  │    fec     │  shared codecs
//!               │  Wsjt77 · Jt72  │  │ LDPC · RS  │  behind traits
//!               │  Wspr50  · Hash │  │ ConvFano   │
//!               └────────┬────────┘  └─────┬──────┘
//!                        │                 │
//!                    ┌───▼─────────────────▼───┐
//!                    │          core           │  Protocol trait, DSP
//!                    │ sync · llr · equalize · │  (resample / GFSK /
//!                    │  pipeline · tx · dsp    │   downsample / subtract)
//!                    └─────────────────────────┘
//! ```
//!
//! Each protocol declares its slot length, tone count, Gray map,
//! Costas / sync pattern, FEC codec and message codec at compile time
//! via the [`Protocol`] trait. The generic code in [`engine`] —
//! coarse sync, fine sync, LLR computation, LDPC / RS / convolutional
//! decode, GFSK synthesis — works for any type that satisfies the
//! trait.
//!
//! ## Quick start
//!
//! ```toml
//! # Cargo.toml
//! [dependencies]
//! mfsk-core = { version = "0.17", features = ["ft8", "ft4"] }
//! ```
//!
//! Round-trip a synthesised FT8 frame through the decoder:
//!
//! ```
//! # #[cfg(all(feature = "ft8", any(feature = "fft-rustfft", feature = "fft-extern")))] {
//! use mfsk_core::Ft8;
//! use mfsk_core::prelude::*;
//!
//! // 1. Encode a message and synthesise 12 kHz PCM. The synth produces
//! //    just the transmitted frame (~12.64 s); pad to the full 15 s slot,
//! //    placed where `tx_buffer_start` says (0.5 s for FT8).
//! let tx = encode(Mode::Ft8, "CQ JA1ABC PM95").expect("encode");
//! let frame = tx.synthesize_i16(&TxAudio::new(12_000, /* freq */ 1500.0), /* amp */ 20_000);
//!
//! let mut audio = vec![0i16; 180_000]; // 15 s @ 12 kHz
//! let start = tx.tx_buffer_start(12_000); // where this mode's buffer goes: 6000 for FT8
//! for (i, &s) in frame.iter().enumerate() {
//!     if start + i < audio.len() { audio[start + i] = s; }
//! }
//!
//! // 2. Decode it back with the mode's defaults (WSJT-X's GUI parameter block).
//! let mut decoder = Decoder::<Ft8>::with_defaults();
//! let result = decoder.decode(&SlotInput::i16(&audio));
//! assert!(!result.rows.is_empty(), "roundtrip must decode");
//! assert_eq!(result.rows[0].decoded.text, "CQ JA1ABC PM95");
//! # }
//! ```
//!
//! `Decoder::<Ft8>` is typed at compile time (the mode's native result and
//! `Extras`); an application that picks the mode at run time holds an
//! [`decoder::AnyDecoder`] (`AnyDecoder::with_defaults(Mode::Ft8)`), the same
//! decoder behind one type, as the README's quick start does.
//!
//! [`encoder::encode`] is the application's route. A protocol builder uses
//! [`engine::tx`] (`message_to_tones::<P>` + `synthesize::<P>`) directly, which
//! is what `encode` calls.
//!
//! ## `no_std` usage
//!
//! ```toml
//! # Cargo.toml — TX-only, no_std + alloc, no FFT backend needed
//! [dependencies]
//! mfsk-core = { version = "0.17", default-features = false, features = ["alloc", "ft8"] }
//! ```
//!
//! Encoding (`message_to_tones` / `synthesize_i16`) never touches `std` — no
//! FFT, no heap-backed collections beyond `alloc::vec::Vec`. This is the
//! same call as the [`ft8::wave_gen`] encoder-only example above; the
//! `alloc ft8` and `alloc ft8 fft-extern` legs of CI's feature-matrix build
//! this exact combination (`.github/workflows/ci.yml`) to confirm it
//! compiles under `#![no_std]`. Decoding additionally needs a
//! [`engine::fft::FftPlanner`] impl — bring your own via `fft-extern` (the
//! embedded ports use this for esp-dsp / CMSIS-DSP) since `fft-rustfft`
//! requires `std`.
//!
//! ```
//! # #[cfg(feature = "ft8")] {
//! use mfsk_core::engine::tx::{message_to_tones, synthesize_i16};
//! use mfsk_core::ft8::Ft8;
//! use mfsk_core::msg::wsjt77::pack77;
//!
//! let msg77 = pack77("CQ", "JA1ABC", "PM95").expect("pack");
//! let tones = message_to_tones::<Ft8>(&msg77);
//! let pcm = synthesize_i16::<Ft8>(&tones, 12_000, /* freq */ 1500.0, /* amp */ 20_000);
//! assert!(!pcm.is_empty());
//! # }
//! ```

// Several clippy lints fight with the style of this crate:
//
// - `too_many_arguments` triggers on inner FEC / DSP helpers that are
//   one-to-one ports of Fortran subroutines; splitting them into
//   "smaller" functions would just obscure the correspondence with
//   the upstream algorithm.
// - `needless_range_loop` flags `for i in 0..N` loops that index into
//   fixed-size arrays. Algorithmic code ported from WSJT-X reads more
//   clearly with the index variable in scope (sync pattern iteration,
//   LDPC check-node passes, Reed-Solomon syndrome computation), so
//   the .iter().enumerate() form is not always an improvement.
// - `unusual_byte_groupings` trips on magic constants where the digit
//   grouping encodes a bit-layout meaning (WSPR bit-reversal constants,
//   LDPC generator polynomial byte boundaries). Normalising the
//   grouping would obscure the intent.
#![allow(
    clippy::too_many_arguments,
    clippy::needless_range_loop,
    clippy::unusual_byte_groupings
)]
// `no_std` build is gated on the absence of the default `std` feature.
// `alloc` is unconditional — every protocol module uses Vec / String,
// so making it optional would just push the dep up to every caller.
// (The `alloc` Cargo feature still exists as a no-op alias kept around
// for back-compat with consumers that listed it explicitly.)
#![cfg_attr(not(feature = "std"), no_std)]

extern crate alloc;

/// Crate version string, taken from Cargo.toml at compile time. Useful
/// for FFI / WASM consumers that need to verify which mfsk-core they
/// actually linked against (e.g. through a [patch.crates-io] path
/// override that didn't get re-fingerprinted).
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

#[cfg(feature = "std")]
pub(crate) mod clock;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod decoder;
pub mod encoder;
pub mod engine;
pub mod fec;
pub mod iq;
pub mod msg;
pub mod prelude;

#[cfg(feature = "ft8")]
pub mod ft8;

#[cfg(feature = "ft4")]
pub mod ft4;

#[cfg(feature = "fst4")]
pub mod fst4;

#[cfg(feature = "fst4w")]
pub mod fst4w;

#[cfg(feature = "wspr")]
pub mod wspr;

#[cfg(feature = "jt9")]
pub mod jt9;

#[cfg(feature = "jt65")]
pub mod jt65;

#[cfg(feature = "q65")]
pub mod q65;

#[cfg(feature = "uvpacket")]
pub mod uvpacket;

#[cfg(feature = "msk144")]
pub mod msk144;

#[cfg(feature = "jtty")]
pub mod jtty;

pub mod registry;
pub mod slotgrid;

/// The crate's own tests and embedded builds reach what the public API keeps
/// private through this module (`internal-testing`, #693). It has no semver
/// promise: anything here may move or go in any release.
#[cfg(feature = "internal-testing")]
#[doc(hidden)]
pub mod __internal {
    /// `engine::pipeline`, the generic decode pipeline (FT4 / FST4).
    #[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
    pub mod pipeline {
        pub use crate::engine::pipeline::{
            GenericPipelineProtocol, SnrCtx, decode_frame, osd_escalation_gates,
            process_candidate_basic, process_candidate_precomputed, refine_candidate_position,
        };
    }
    /// FT8's band baseband (`ft8::decode_block::band_bb`): the whole band as one 3 kHz baseband, one read of the
    /// audio, the subtraction on it. Experimental, measured in `hosttest/embedded-host` and
    /// `docs/notes/MIDRANGE_EMBEDDED_EVAL.md`; no semver.
    #[cfg(all(feature = "ft8", any(feature = "fft-rustfft", feature = "fft-extern")))]
    pub mod ft8_band_bb {
        pub use crate::ft8::decode_block::band_bb::*;
    }
    /// FT8's low-memory decode that reads the audio again for each group of candidates (`decode_block_low_mem`, `LowMem`): internal since 2026-12-01.
    /// Beaten by the cells flow's late path on cost and recall on every axis measured (`docs/notes/P1_P2_DECODER_DESIGN.md` 5.1), so it is not public API;
    /// `hosttest/embedded-host` and the crate's tests reach it here. No semver.
    #[cfg(all(feature = "ft8", any(feature = "fft-rustfft", feature = "fft-extern")))]
    pub mod ft8_low_mem {
        pub use crate::ft8::decode_block::process_candidates::{
            FineMode, LowMem, decode_block_low_mem,
        };
    }
    /// `ApHint::with_message` (an expected whole message, FT8 pass 13): crate-internal in this release, the public way to
    /// name a `/P`, `/R` or hashed call being `ApHint::call1` / `call2` (#793 review). The crate's tests and measurements
    /// reach it here. No semver.
    pub mod ap {
        /// `hint` with `text` expected as a whole message (`???` for an unknown word in a three-word message).
        pub fn with_message(
            hint: crate::msg::ap::ApHint,
            text: &str,
        ) -> Result<crate::msg::ap::ApHint, crate::msg::wsjt77::Pack77Error> {
            hint.with_message(text)
        }
    }
    /// `engine::protocol` items reopened for the same tests.
    pub mod protocol {
        pub use crate::engine::protocol::bp_pooled::BpPooledFec;
    }
    /// FT4 timing probes of `engine::sync2d`.
    #[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
    pub mod sync2d {
        pub use crate::engine::sync2d::testing::{
            buffer_addrs, ft4_aligned_cd0_bench, ft4_sync_ref_prep_bench,
        };
    }
    /// Diagnostics inside the FEC kernels.
    pub mod fec {
        #[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
        pub mod ldpc {
            pub use crate::fec::ldpc::osd::testing::npre1_pattern_counts;
        }
        #[cfg(feature = "fst4")]
        pub mod ldpc240_101 {
            pub use crate::fec::ldpc240_101::testing::fst4_osd_diag_force_old;
        }
    }
    /// The frame family's engine request (`ft8` / `ft4` / `fst4`).
    #[cfg(all(
        any(feature = "fft-rustfft", feature = "fft-extern"),
        any(feature = "ft8", feature = "ft4", feature = "fst4")
    ))]
    pub mod msg {
        pub mod decode_request {
            pub use crate::msg::decode_request::*;
        }
    }
    #[cfg(feature = "ft8")]
    pub mod ft8 {
        pub mod decode_block {
            #[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
            pub use crate::ft8::decode_block::spectrogram::compute_spectrogram_f32_timed;
        }
    }
    #[cfg(feature = "fst4")]
    pub mod fst4 {
        #[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
        pub mod rung_major {
            pub use crate::fst4::rung_major::*;
        }
    }
    #[cfg(all(feature = "wspr", any(feature = "fft-rustfft", feature = "fft-extern")))]
    pub mod wspr {
        pub use crate::wspr::decode_request::DecodeRequest;
        pub mod decode_request {
            pub use crate::wspr::decode_request::*;
        }
        pub mod decode {
            pub use crate::wspr::decode::testing::{debug_refined_sync, decode_scan_subtract};
        }
        #[cfg(feature = "std")]
        pub mod osd {
            pub mod capture {
                pub use crate::wspr::osd::capture::*;
            }
        }
    }
    #[cfg(all(feature = "jt9", any(feature = "fft-rustfft", feature = "fft-extern")))]
    pub mod jt9 {
        pub use crate::jt9::decode_request::DecodeRequest;
        pub mod decode_request {
            pub use crate::jt9::decode_request::*;
        }
    }
    #[cfg(all(feature = "jt65", any(feature = "fft-rustfft", feature = "fft-extern")))]
    pub mod jt65 {
        pub use crate::jt65::decode_request::DecodeRequest;
        pub mod decode_request {
            pub use crate::jt65::decode_request::*;
        }
    }
    #[cfg(all(feature = "q65", any(feature = "fft-rustfft", feature = "fft-extern")))]
    pub mod q65 {
        pub use crate::q65::decode_request::{DecodeRequest, MultiPeriodRequest};
        pub mod decode_request {
            pub use crate::q65::decode_request::*;
        }
    }
}

// Flatten commonly-used types to the crate root.
pub use crate::engine::{
    DecodeContext, FecCodec, FecOpts, FecResult, FrameLayout, MessageCodec, MessageFields,
    ModulationParams, Protocol, ProtocolId, SAMPLE_RATE_HZ, SyncBlock, SyncFrontEnd, SyncMode,
};
pub use crate::registry::{Mode, PROTOCOLS, ProtocolMeta, by_id, by_name, for_protocol_id};

#[cfg(feature = "fst4")]
pub use crate::fst4::Fst4s60;
#[cfg(feature = "ft4")]
pub use crate::ft4::Ft4;
#[cfg(feature = "ft8")]
pub use crate::ft8::Ft8;
#[cfg(feature = "jt9")]
pub use crate::jt9::Jt9;
#[cfg(feature = "jt65")]
pub use crate::jt65::Jt65;
#[cfg(feature = "q65")]
pub use crate::q65::Q65a30;
#[cfg(feature = "uvpacket")]
pub use crate::uvpacket::{UvExpress, UvRobust, UvStandard, UvUltraRobust};
#[cfg(feature = "wspr")]
pub use crate::wspr::Wspr;

// Markdown-doc doctest hooks: pulls each file's fenced `rust` code
// blocks into `cargo test --doc` so a renamed/removed API breaks the
// build here instead of silently rotting in prose. `#[cfg(doctest)]`
// keeps these out of normal builds and the generated docs.rs page;
// non-`rust`-tagged fences (shell commands, ASCII diagrams) must be
// tagged accordingly in the source file or rustdoc treats them as
// Rust too.
#[doc = include_str!("../../README.md")]
#[cfg(doctest)]
struct MarkdownDoctestsReadme;

#[doc = include_str!("../../docs/reference/LIBRARY.md")]
#[cfg(doctest)]
struct MarkdownDoctestsLibrary;

#[doc = include_str!("../../docs/reference/LIBRARY.ja.md")]
#[cfg(doctest)]
struct MarkdownDoctestsLibraryJa;

#[doc = include_str!("../../docs/reference/BINDINGS.md")]
#[cfg(doctest)]
struct MarkdownDoctestsBindings;

#[doc = include_str!("../../docs/reference/BINDINGS.ja.md")]
#[cfg(doctest)]
struct MarkdownDoctestsBindingsJa;

#[doc = include_str!("../../docs/reference/EMBEDDED.md")]
#[cfg(doctest)]
struct MarkdownDoctestsEmbedded;

#[doc = include_str!("../../docs/reference/EMBEDDED.ja.md")]
#[cfg(doctest)]
struct MarkdownDoctestsEmbeddedJa;

#[doc = include_str!("../../docs/reference/UVPACKET.md")]
#[cfg(doctest)]
struct MarkdownDoctestsUvpacket;

#[doc = include_str!("../../docs/reference/UVPACKET.ja.md")]
#[cfg(doctest)]
struct MarkdownDoctestsUvpacketJa;

#[doc = include_str!("../../docs/reference/MANUAL_M5STICKS3.md")]
#[cfg(doctest)]
struct MarkdownDoctestsManualM5StickS3;

#[doc = include_str!("../../docs/reference/MANUAL_M5STICKS3.ja.md")]
#[cfg(doctest)]
struct MarkdownDoctestsManualM5StickS3Ja;
