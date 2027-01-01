//! # `engine` — protocol traits, DSP, sync, pipeline
//!
//! Generic MFSK (M-ary frequency-shift-keying) primitives for WSJT-family
//! amateur-radio digital modes (FT8, FT4, FT2, FST4, JT9, JT65, WSPR).
//!
//! This module defines *protocol traits* whose associated constants describe
//! modulation / frame / FEC / message-codec parameters, plus generic pipeline
//! code parameterised by those traits. Per-protocol modules ([`crate::ft8`],
//! [`crate::ft4`], …) provide zero-sized types that implement the traits — all
//! dispatch is monomorphised, so there is no runtime cost vs. hand-written
//! per-protocol code.
//!
//! ## Zero-cost dispatch philosophy
//!
//! - **Hot paths** (sync correlation, LLR, FEC inner loops, DSP) take
//!   `P: Protocol` as a compile-time type parameter. Each concrete protocol
//!   produces its own monomorphised copy — LLVM sees a fully-specialised
//!   function and can autovectorise / drop bounds checks.
//! - **Cold paths** (message codec callbacks, CLI glue, FFI boundary) may
//!   legitimately use `dyn MessageCodec` / `Box<dyn …>` where ergonomics
//!   beat the negligible virtual-call cost.
//!
//! ## Re-export layout
//!
//! Commonly-used types (`Protocol`, `ModulationParams`, `FrameLayout`,
//! `FecCodec`, `MessageCodec`, `ProtocolId`, `SyncMode`, `SyncBlock`,
//! `DecodeContext`, `FecOpts`, `FecResult`, `MessageFields`) are also
//! re-exported at the crate root for ergonomics.

pub mod alignment;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod baseline;
pub mod dsp;
pub mod equalize;
pub mod fft;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod frame;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod fst4_coarse;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod ft4_coarse;
pub mod gray;
// Pure bit-permutation, no FFT/complex-number dependency — ungated
// like `protocol`/`tx`/`scalar` so embedded TX-only builds can use it
// too (WSPR's own TX path is a potential future consumer).
pub mod interleave;
// Decode-side modules go through the `engine::fft` trait abstraction;
// gated on the meta-feature (true if any of fft-rustfft / fft-microfft
// / fft-extern is on). Embedded TX-only builds with no FFT backend
// still get `protocol`, `tx`, equalize, and the synthesis-side dsp
// helpers (gfsk, resample, subtract).
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub(crate) mod combining;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod llr;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub(crate) mod pipeline;
pub mod protocol;
pub mod scalar;
// Audio read forward from a store (an SD card, a slice): the mode-independent half of a low-memory decoder.
#[cfg(feature = "alloc")]
pub mod source;
// Routes through `engine::fft` (#390), so it builds under either FFT
// backend, like `sync` / `llr` / `pipeline`.
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod search;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod spectrogram;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod sync;
#[cfg(any(feature = "fft-rustfft", feature = "fft-extern"))]
pub mod sync2d;
pub mod tx;
// `sin` / `cos` without libm's large-argument reduction under no_std (`trig.rs`'s doc)
#[cfg(all(feature = "cells-flow", feature = "ft8"))]
pub(crate) mod small_sort;
pub(crate) mod trig;

pub use protocol::{
    BpKind, DecodeContext, FecCodec, FecOpts, FecResult, FrameLayout, LlrTail, MessageCodec,
    MessageFields, ModulationParams, Protocol, ProtocolId, SAMPLE_RATE_HZ, SpectrumWindow,
    SyncBlock, SyncFrontEnd, SyncMode, tone_spacing_hz,
};
