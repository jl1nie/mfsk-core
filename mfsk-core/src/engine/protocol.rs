//! Protocol trait hierarchy.
//!
//! A `Protocol` is a zero-sized type that ties together the four axes of
//! variation across WSJT-family digital modes:
//!
//! | Axis               | Trait              | Examples                          |
//! |--------------------|--------------------|-----------------------------------|
//! | Tones / baseband   | `ModulationParams` | 8-FSK @ 6.25 Hz (FT8) vs 4-FSK (FT4) |
//! | Frame layout       | `FrameLayout`      | Costas pattern, sync positions    |
//! | FEC                | `FecCodec`         | LDPC(174,91) / Reed–Solomon / Fano |
//! | Message payload    | `MessageCodec`     | WSJT 77-bit / JT 72-bit / WSPR 50 |
//!
//! Splitting the traits lets implementations share code: FT4 reuses FT8's
//! `Ldpc174_91` and `Wsjt77Message` and differs only in `ModulationParams` +
//! `FrameLayout`, so SIMD optimisations to the shared LDPC decoder
//! automatically benefit every LDPC-based protocol.

/// The PCM sample rate every protocol in this crate is defined against,
/// in Hz.
///
/// Not a tunable: WSJT-X's own modes are specified at 12 kHz, and every
/// `ModulationParams` constant here derives from it — `SYMBOL_DT =
/// NSPS / SAMPLE_RATE_HZ`, `TONE_SPACING_HZ = SAMPLE_RATE_HZ / NSPS`.
/// Faithful porting is the crate's premise, so this is a domain
/// constant rather than a parameter, and nothing is set up to vary it.
///
/// It exists as a name because it was previously spelled three times
/// under two names in three modules (issue #321) — `uvpacket::tx`,
/// `ft8::decode_block::types` and `engine::dsp::msk::FS_HZ`, the last
/// of which is `pub` and so advertised the crate's sample rate under a
/// name suggesting it belonged to MSK144.
///
/// **The remaining bare `12_000.0` literals are still literals, but
/// they are no longer unclassified** (issue #323, closing out #321's
/// deferral). #321 declined to replace them mechanically and that
/// stands — each reads unambiguously in its own context. What was
/// missing was the distinction #307/#309 actually need, and it has now
/// been drawn over all 120 sites: 47 are in test code and 13 in prose,
/// leaving 60 in production, each one of four kinds. Only the last
/// would have to change for a receiver that analyses at something
/// other than 12 kHz.
///
/// - **Modulation spec.** `SYMBOL_DT = NSPS / 12_000`,
///   `TONE_SPACING_HZ = 12_000 / NSPS`, and the per-sub-mode
///   `DownsampleCfg::tone_spacing_hz` literals in `fst4::decode`. Fixed
///   properties of the *transmitted* signal; correct to hardcode
///   however a receiver chooses to sample it.
/// - **Synthesiser output rate.** `sample_rate: 12_000.0` on every
///   `GfskCfg` / wave-gen config. The rate this crate *writes*, which
///   is the same WSJT-X convention seen from the other side.
/// - **Raw-PCM ingest grid.** Sample-count↔seconds conversions and
///   mixer phase increments — `ft8::refine_fine`'s `0.5 * 12_000`,
///   `ft8::decode`'s `dt_fit_limit_b`,
///   `msk144::{sync, decode, spd}`. Correct only while ingest is
///   12 kHz, which `engine::dsp::resample::resample_to_12k` guarantees
///   at the decode entry point. That guarantee has one owner, which is
///   why a hundred call sites can assume it. **One entry takes 8 kHz
///   instead:** the FT8 low-memory decoders (`ft8::decode_block::Ft8Rate`),
///   for a radio whose audio is 8 kHz; their spectrogram frame / FFT and
///   the first stage of the 200 Hz cascade are in its samples, and
///   nothing downstream of the 200 Hz baseband knows the rate.
/// - **Analysis grid.** The receiver's own FFT resolution and
///   downsample rate — the kind #309's streaming DDC front end would
///   have to parametrise. These are the sites a rate-varying refactor
///   must visit, so they are named here rather than rediscovered:
///
///   | site | what it is |
///   |---|---|
///   | `ft8::params::DF` | FT8 coarse-sync bin width (`12_000/NFFT1`) |
///   | `ft8::decode_block::{spectrogram, cd0_fir}` | the low-memory path's frame, FFT, step and stage 1: `Ft8Rate` |
///   | `engine::ft4_coarse::DF_HZ` | FT4 coarse-sync bin width |
///   | `jt9::softsym::FSAMPLE_DOWN` | JT9 downsampled rate (`12_000/NDOWN`) |
///   | `jt9::softsym`'s two `df1` | JT9 `NFFT1` bin width, envelope + `downsam9` |
///   | `wspr::baseband`'s `df` | WSPR whole-slot FFT bin width |
///   | `msk144::spd`'s `fs` / `df` | MSK144 spectral-detector grid |
///   | `engine::sync::SyncDims::ds_rate` | see that field's own note |
///
///   FST4's analysis-grid sites are already parametrised
///   (`SyncDims::of(sample_rate_hz)`, `DdcCascadeConfig::input_rate_hz`)
///   because #307 needed them to be. No other protocol has that
///   requirement in flight today.
///
/// One result worth stating separately, because #323 assumed the
/// opposite: `wspr::ddc` — the one place outside FST4 where a
/// non-12 kHz analysis rate is already real production behaviour — is
/// correctly *named* but not parametrised. See `wspr::ddc::mixer_table`.
pub const SAMPLE_RATE_HZ: f32 = 12_000.0;

use alloc::string::String;
use alloc::vec::Vec;

/// Runtime protocol tag — used at FFI boundaries where generics cannot cross
/// the C ABI. Order is stable; append new variants at the end.
#[repr(u8)]
#[derive(Copy, Clone, Debug, Eq, PartialEq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[non_exhaustive]
pub enum ProtocolId {
    /// FT8 — 15 s slot, 8-FSK, LDPC(174,91), 77-bit message.
    Ft8 = 0,
    /// FT4 — 7.5 s slot, 4-FSK, LDPC(174,91), 77-bit message.
    Ft4 = 1,
    /// FT2 (experimental / contest variant).
    Ft2 = 2,
    /// FST4 — 60 s slot, 4-FSK, LDPC(240,101) + CRC-24, 77-bit message.
    Fst4 = 3,
    /// JT65 — 60 s slot, 65-tone FSK, Reed-Solomon(63,12), 72-bit message.
    Jt65 = 4,
    /// JT9 — 60 s slot, 9-FSK, convolutional r=½ K=32 + Fano, 72-bit message.
    Jt9 = 5,
    /// WSPR — 120 s slot, 4-FSK, convolutional r=½ K=32 + Fano, 50-bit message.
    Wspr = 6,
    /// Q65 — 65-tone FSK, QRA(15,65) over GF(64), 77-bit Wsjt77 message.
    /// Multiple T/R-period × tone-spacing variants share this tag at the
    /// FFI level; the protocol-layer ZST disambiguates.
    Q65 = 7,
    /// uvpacket — 4-GFSK packet protocol for narrow-FM voice channels
    /// at U/VHF (Rayleigh-fading-tolerant). 4 sub-modes share this
    /// family ID; the protocol-layer ZST disambiguates.
    UvPacket = 8,
    /// FST4W — WSPR-style beacon on FST4's modulation: 4-GFSK, LDPC(240,74) +
    /// CRC-24, a 50-bit WSPR-type payload. Four T/R periods (120, 300, 900,
    /// 1800 s) share this family ID; the protocol-layer ZST disambiguates.
    Fst4w = 9,
}

/// Tone spacing for a modulation index `hmod` at `nsps` samples per symbol
/// (12 kHz): `h / T` with `T = nsps / 12 000`. What
/// [`ModulationParams::TONE_SPACING_HZ`] is for every mode whose tones are
/// spaced at the modulation index; written as a function so that no
/// implementation hand-types the number (FT4's `20.833` was one f32 step off).
pub const fn tone_spacing_hz(hmod: f32, nsps: u32) -> f32 {
    hmod * 12_000.0 / nsps as f32
}

/// Baseband modulation parameters (tones, symbol rate, Gray mapping, Gaussian
/// shaping and the tunable DSP ratios the pipeline reads per protocol).
///
/// All constants are evaluated at compile time; the trait carries no data so
/// implementors are typically zero-sized types.
pub trait ModulationParams: Copy + Default + 'static {
    /// Number of FSK tones (M in M-ary FSK).
    const NTONES: u32;

    /// Information bits carried per modulated symbol (= log2(NTONES)).
    const BITS_PER_SYMBOL: u32;

    /// Samples per symbol at the 12 kHz pipeline sample rate.
    const NSPS: u32;

    /// Symbol duration in seconds (= NSPS / 12000).
    ///
    /// Derived, and never overridden: across all 24 protocol types the
    /// hand-written values were bit-identical to this (checked 2026-10-09,
    /// #419).
    const SYMBOL_DT: f32 = Self::NSPS as f32 / 12_000.0;

    /// Spacing between adjacent tones, in Hz.
    ///
    /// Required, with no default, so that a new mode cannot inherit a value
    /// that is wrong for it: the spacing is `h / T` for most modes, but Q65's
    /// sub-modes B…E space their tones `2^(letter − 1)` times wider. Write
    /// `tone_spacing_hz(Self::GFSK_HMOD, Self::NSPS)` for the `h / T` case,
    /// and multiply it for the others.
    const TONE_SPACING_HZ: f32;

    /// Gray-code map: `GRAY_MAP[tone_index]` returns the NATURAL-bit pattern
    /// for that tone. The map covers at least the data alphabet
    /// (`2^BITS_PER_SYMBOL` entries) and at most the full tone set
    /// (`NTONES` entries). Protocols whose sync tones are part of
    /// the data alphabet (FT8 / FT4 / FST4 / WSPR) have
    /// `len() == NTONES == 2^BITS_PER_SYMBOL`; protocols that
    /// reserve additional sync-only tones (JT9, JT65, Q65) either
    /// trim the map to the data alphabet (JT9: 8 entries for 9
    /// tones) or extend it with identity over the sync slots
    /// (JT65 / Q65). Pinned by `tests/protocol_invariants.rs`.
    const GRAY_MAP: &'static [u8];

    // ── GFSK shaping ────────────────────────────────────────────────────
    /// Gaussian bandwidth-time product. FT8 = 2.0, FT4 = 1.0, FST4 ≈ 1.0.
    const GFSK_BT: f32;
    /// Modulation index h — the phase increment per symbol is `2π · h`.
    /// FT8 and FT4 both use 1.0 (orthogonal tones at `1/T` spacing).
    const GFSK_HMOD: f32;

    // ── Per-protocol DSP ratios ─────────────────────────────────────────
    // (The coarse-sync front end's own three — `NFFT_PER_SYMBOL_FACTOR`,
    // `NSTEP_PER_SYMBOL`, `NDOWN` — are on `SyncFrontEnd`.)

    /// LLR scale factor applied after standard-deviation normalisation.
    /// FT8 uses 2.83 (empirical, from WSJT-X ft8b.f90). Different
    /// bits-per-symbol counts may shift the optimum — FT4's 2-bit LLR
    /// dynamics are not identical to FT8's 3-bit case.
    const LLR_SCALE: f32 = 2.83;

    /// Maximum coherent-integration depth for the 3rd LLR variant.
    /// `compute_llr` builds three variants `llra/llrb/llrc` from
    /// `nsym` ∈ `{1, 2, LLR_NSYM_MAX}` symbol blocks. WSJT-X uses
    /// `nsym=1, 2, 4` for FT4 (`get_ft4_bitmetrics.f90:69-71`); we
    /// default to `nsym=3` (FT8 path is calibrated to it). FT4
    /// overrides to `4` for an extra ~3 dB SNR boost on stable
    /// signals — closes the recall gap on real-WAV recordings. FST4
    /// overrides to `8`, matching WSJT-X's own 1/2/4/8-symbol
    /// correlation ladder in `get_fst4_bitmetrics.f90` (issue #146 —
    /// FST4 had silently been using the uncalibrated FT8 default of
    /// 3, never wired to its own bit-metric depth).
    /// Any value ≥ 1 works — `nt = NTONES^nsym` combination
    /// hypotheses are computed generically, no per-nsym lookup table
    /// — but cost grows exponentially with `nsym`, so keep it at the
    /// WSJT-X-matched depth for the protocol rather than raising it
    /// further.
    const LLR_NSYM_MAX: u32 = 3;

    /// Optional extra coherent-integration depth strictly between the
    /// `nsym=2` and `nsym=LLR_NSYM_MAX` variants, populating [`LlrSet`]'s
    /// `llre` slot. `None` for every protocol whose ladder has no gap
    /// (FT8: {1,2,3}; FT4: {1,2,4}) — `llre` stays empty and costs
    /// nothing. FST4 overrides to `Some(4)`: WSJT-X's
    /// `get_fst4_bitmetrics.f90` tries all four of nsym ∈ {1,2,4,8}
    /// (`fst4_decode.f90:429-433`), but `LLR_NSYM_MAX=8` alone only
    /// gives `compute_llr_generic` two depths + the deepest ({1,2,8}) —
    /// nsym=4 would otherwise never run. Diagnostic measurement (issue
    /// #146, `fst4_diag_nsym4_ladder` in `tests/fst4_sweep.rs (removed 2026-12-11, in git history)`) found a
    /// real but modest effect: a standalone nsym=4 pass recovered 4/43
    /// (~9%) of near-threshold FST4-30 AWGN failures and 2/38 (~5%) of
    /// FST4-300's, over and above the existing {1,2,8,d} ladder.
    ///
    /// [`LlrSet`]: crate::engine::llr::LlrSet
    const LLR_NSYM_MID: Option<u32> = None;

    /// Optional 77-bit pre-LDPC scrambler. WSJT-X applies an
    /// FT4-specific scrambler in `genft4.f90:67`
    /// (`msgbits=mod(msgbits+rvec,2)`) before computing CRC-14 and
    /// running LDPC encode; the receiver removes it after LDPC
    /// decode + CRC verify (`ft4_decode.f90:430`). Without this our
    /// decoder converges on a valid codeword whose unscrambled
    /// payload is the WSJT-X-transmitted message — but emerges as
    /// nonsense because we never undo the XOR.
    ///
    /// Default `None` (FT8 / others don't scramble); FT4 and FST4
    /// both override to the same 77-element `rvec` (WSJT-X
    /// `genfst4.f90:29-31` uses the identical array to
    /// `genft4.f90`'s). Length must be 77 when set.
    const INFO_SCRAMBLE_RVEC: Option<&'static [u8]> = None;

    /// Window function applied per `NSPS`-sample chunk in
    /// [`crate::engine::sync::compute_spectra`] before the NFFT1 FFT.
    /// Default = [`SpectrumWindow::Rectangular`] (preserves FT8's
    /// existing synth-roundtrip behaviour); FT4 overrides to
    /// [`SpectrumWindow::Nuttall4`] to match WSJT-X
    /// `getcandidates4.f90:22` and suppress sidelobe leakage that
    /// otherwise inflates the per-bin baseline near strong signals.
    const SPECTRUM_WINDOW: SpectrumWindow = SpectrumWindow::Rectangular;
}

/// Window function applied to each NSPS-sample chunk before the
/// coarse-sync FFT. See [`ModulationParams::SPECTRUM_WINDOW`].
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum SpectrumWindow {
    /// No window (multiplied by 1.0). Default. Suitable for synth
    /// roundtrip and for protocols whose sync metric tolerates
    /// rectangular-window sidelobes.
    Rectangular,
    /// Nuttall-4 window (a0=0.3635819, a1=0.4891775, a2=0.1365995,
    /// a3=0.0106411). Matches WSJT-X `getcandidates4.f90`/
    /// `getcandidates.f90` (FT4 / FT8 respectively in WSJT-X, though
    /// in our port only FT4 currently opts in — FT8's existing path
    /// is calibrated to rectangular).
    Nuttall4,
}

/// One Costas / pilot block: a contiguous run of tones starting at a specific
/// symbol index within the frame.
///
/// FT8 has three identical blocks (positions 0/36/72, same Costas-7 pattern);
/// FT4 has four *different* blocks (positions 0/33/66/99, each a permutation
/// of `[0,1,2,3]`). The trait is shaped to accommodate both.
#[derive(Copy, Clone, Debug)]
pub struct SyncBlock {
    /// Symbol index (0-based) where this block starts.
    pub start_symbol: u32,
    /// Tone sequence for this block. `pattern.len()` is the block length.
    pub pattern: &'static [u8],
}

/// How sync information is carried in the channel symbol stream.
///
/// * `Block` — dedicated contiguous sync blocks (Costas arrays) occupy
///   specific symbol positions, with data symbols filling the rest. Used by
///   FT8, FT4, FST4.
/// * `Interleaved` — every channel symbol carries one sync bit (fixed
///   position within the tone index) AND payload bits. The sync bits
///   concatenated across the frame form a known pseudorandom vector.
///   Used by WSPR: `tone = 2·data_bit + sync_bit`, so LSB of each
///   4-FSK symbol reproduces the 162-bit `npr3` sync vector.
#[derive(Copy, Clone, Debug)]
pub enum SyncMode {
    Block(&'static [SyncBlock]),
    Interleaved {
        /// Position of the sync bit within the tone index, LSB-first.
        /// WSPR = 0 (LSB).
        sync_bit_pos: u8,
        /// Sync vector, one bit per frame symbol. Length == `N_SYMBOLS`.
        vector: &'static [u8],
    },
}

impl SyncMode {
    /// Block list for `Block` mode; empty slice for `Interleaved`.
    /// Sync/LLR/TX helpers that only handle block-structured sync can iterate
    /// this unconditionally — they will no-op on WSPR-style protocols, which
    /// then need their own interleaved-sync pipeline entry point.
    pub const fn blocks(&self) -> &'static [SyncBlock] {
        match self {
            SyncMode::Block(b) => b,
            SyncMode::Interleaved { .. } => &[],
        }
    }
}

/// Frame structure: data / sync symbol counts, the ordered list of sync
/// blocks, and the TX-side nominal start offset.
pub trait FrameLayout: Copy + Default + 'static {
    /// Data symbols carrying FEC-coded payload.
    const N_DATA: u32;

    /// Sync symbols (sum of `pattern.len()` across `SYNC_BLOCKS`).
    const N_SYNC: u32;

    /// Total channel symbols per frame (= N_DATA + N_SYNC). Excludes any
    /// GFSK ramp-up / ramp-down symbols that are a shaping artifact.
    const N_SYMBOLS: u32 = Self::N_DATA + Self::N_SYNC;

    /// Ramp symbols around the frame, both sides together (FT4: 2, one each side, as
    /// `gen_ft4wave` builds; FT8 and every other mode: 0, the ramp inside the first and last
    /// symbol). The transmitter's lead is `N_RAMP / 2` symbols
    /// ([`synth_lead_samples`](crate::engine::tx::synth_lead_samples)); it must be 2 exactly when
    /// the waveform is `Waveform::Ft4`, which is what synthesises those symbols.
    const N_RAMP: u32;

    /// Sync-symbol layout. Most WSJT protocols use `SyncMode::Block` with
    /// dedicated Costas blocks (FT8/FT4/FST4); WSPR uses `SyncMode::Interleaved`
    /// with a per-symbol sync bit. Callers that only support block sync should
    /// read `SYNC_MODE.blocks()` and treat an empty slice as "unsupported".
    const SYNC_MODE: SyncMode;

    /// Nominal TX/RX slot length in seconds (informational — used by
    /// schedulers and UI, not by the DSP pipeline). FT8 = 15 s, FT4 = 7.5 s.
    const T_SLOT_S: f32;

    /// Time (seconds) from the start of the slot-audio buffer to the start
    /// of the first frame symbol — the "dt = 0" reference point used by
    /// sync, signal subtraction, and DT reporting. FT8 = 0.5, FT4 = 0.5.
    const TX_START_OFFSET_S: f32;

    /// Where WSJT-X's transmitter starts this mode's audio, in milliseconds from the start of the
    /// slot, when that is not where the frame lands at DT = 0: `Modulator::start`'s `delay_ms`
    /// (`Modulator/Modulator.cpp:163-168`). `None` (the default) means it is the DT = 0 placement,
    /// `TX_START_OFFSET_S` less the lead ramp, which is what upstream does for FT8 (500), FST4-15 and
    /// Q65-15/30 (500) and every 1 s mode (1000). Only FT4 differs: `Some(300)`, ~150 ms ahead of
    /// DT = 0 (upstream gives no reason in the source). Read through
    /// [`tx_buffer_start`](crate::engine::tx::tx_buffer_start), not directly.
    const TX_DELAY_MS: Option<u32> = None;

    /// Optional bit interleaver: permutation table such that
    /// `cw[CODEWORD_INTERLEAVE[j]]` is the codeword bit transmitted at
    /// **channel-bit position** `j`. Length must equal
    /// `<Self as Protocol>::Fec::N` when `Some`.
    ///
    /// `None` (default) means the codeword bits flow into the channel in
    /// natural order — what FT8 / FT4 / FST4 / WSPR / JT9 / JT65 / Q65
    /// all do, since their existing FECs and operating channels make
    /// burst-error tolerance a non-issue (or it's handled inside the FEC,
    /// as Q65's QRA does symbol-level dispersion).
    ///
    /// `Some(table)` is for codecs targeting **time-selective fading**
    /// channels where a deep fade null can wipe out consecutive channel
    /// bits. The interleaver spreads consecutive codeword bits across the
    /// frame so the same fade null hits scattered codeword bits, which
    /// soft-decision LDPC handles well. The table is a permutation of
    /// `0..codeword_bits`; a polynomial form `INTERLEAVE[j] = (s * j)
    /// mod n` with `gcd(s, n) = 1` gives uniform stride spacing.
    ///
    /// Both [`crate::engine::tx::codeword_to_itone`] and the pipeline's
    /// LLR-deinterleave step honour this constant; protocols that
    /// override get TX/RX symmetry for free.
    const CODEWORD_INTERLEAVE: Option<&'static [u16]> = None;
}

// ──────────────────────────────────────────────────────────────────────────
// FEC
// ──────────────────────────────────────────────────────────────────────────

/// LDPC belief-propagation check-node update kernel.
///
/// `SumProduct` is the WSJT-X-equivalent log-domain sum-product update
/// (the `2·atanh(∏ tanh(L/2))` formula). `NormalizedMinSum` and
/// `OffsetMinSum` are min-sum approximations that skip the
/// transcendental functions entirely — significantly faster on
/// FPU-poor embedded targets at a small (typically <0.2 dB on Q65 /
/// FT8 / FT4 thresholds with α=0.75 or β=0.5) SNR cost.
///
/// Both min-sum variants use the standard min1/min2 trick (track the
/// two smallest |L| at each check node) plus XOR-accumulated signs,
/// so the per-iteration cost is roughly O(check_degree) instead of
/// the sum-product's O(check_degree²) for the per-edge `tanh`-cache
/// lookups.
///
/// Use `SumProduct` on host targets (default), `NormalizedMinSum` or
/// `OffsetMinSum` on `no_std` / FPU-limited builds.
#[derive(Copy, Clone, Debug, Default)]
pub enum BpKind {
    /// WSJT-X-equivalent log-domain sum-product. Default — best
    /// accuracy, reference output.
    #[default]
    SumProduct,
    /// Normalised min-sum: `L_c→v ≈ α · sign(∏) · min|L|`. Typical
    /// `alpha ≈ 0.75`. Trades ~0.05–0.15 dB threshold for ~3-5×
    /// faster check-node update on f32, more on fixed-point.
    NormalizedMinSum {
        /// Magnitude scale factor, typically `0.7..=0.9`.
        alpha: f32,
    },
    /// Offset min-sum: `L_c→v ≈ sign(∏) · max(min|L| − β, 0)`.
    /// Typical `beta ≈ 0.5`. Performs slightly differently from NMS
    /// near low SNR; included for sweep comparison and parity with
    /// the LDPC literature.
    OffsetMinSum {
        /// Magnitude offset, typically `0.0..=1.0`.
        beta: f32,
    },
}

/// Options controlling FEC decoding depth / fall-backs.
///
/// This is deliberately a plain data struct rather than a trait — it describes
/// *how* to decode, not *what* code to use. Codecs ignore fields that don't
/// apply (e.g. convolutional decoders ignore `osd_depth`).
#[derive(Copy, Clone, Debug)]
pub struct FecOpts<'a> {
    /// Maximum belief-propagation iterations (LDPC).
    pub bp_max_iter: u32,
    /// Ordered-statistics-decoding search depth (0 disables OSD fallback).
    pub osd_depth: u32,
    /// Optional a-priori hint: bits whose LLR should be clamped to a strong
    /// known value before decoding. `Some((mask, values))` where `mask[i] == 1`
    /// means `values[i]` is locked to `values[i]`.
    ///
    /// Lifetime is per-call: the caller allocates the AP vectors for the
    /// duration of this decode — typical usage builds a `Vec<u8>` from an
    /// `ApHint` and borrows into `FecOpts` for a single `decode_soft` call.
    pub ap_mask: Option<(&'a [u8], &'a [u8])>,
    /// How far above the strongest channel observation an AP-locked bit
    /// is clamped: `apmag = max(|llr|) * ap_mag_scale`.
    ///
    /// **Upstream uses a different value per protocol**, which this was
    /// previously blind to: `1.01` for FT8 through WSJT-X 2.7 and `1.1`
    /// from 3.0 (`ft8b.f90`), `1.1` for FT4 (`ft4_decode.f90:327`) and
    /// FST4 (`fst4_decode.f90:418`). Both codecs here hardcoded 1.01, so
    /// FT4 and FST4 gave their AP bits a weaker vote than WSJT-X gives
    /// them — and FT8/FT4 share `Ldpc174_91`, so the codec cannot know
    /// which it is serving. The caller does.
    ///
    /// Default 1.01, so an unset caller keeps the previous behaviour.
    pub ap_mag_scale: f32,
    /// Optional integrity verifier called when the FEC reaches a
    /// parity-converged candidate. Returning `false` rejects the
    /// candidate and BP keeps iterating; returning `true` accepts.
    /// `None` accepts unconditionally — appropriate for FEC users
    /// whose message codec carries no inline integrity field.
    ///
    /// Typical use: pipeline code threads `<P::Msg as
    /// MessageCodec>::verify_info` here so that, e.g., FT8/FT4/FST4
    /// reject parity-only candidates whose CRC-14 doesn't pass.
    pub verify_info: Option<fn(&[u8]) -> bool>,
    /// How many snapshots of the BP variable-node sum the OSD fallback tries, in
    /// order: after 1 iteration, after 2, after 3 (`decode174_91.f90`'s `maxosd`,
    /// its `zsave(:,1..maxosd)`). Default 2, what `ft8b.f90` and `ft4_decode.f90`
    /// pass; `ft4_decode.f90` passes 3 for a candidate within `napwid` (50 Hz) of the
    /// operator's QSO frequency. `Ldpc174_91` reads it; the other codecs ignore it.
    pub osd_snapshots: u32,
    /// LDPC BP check-node update kernel. Defaults to `SumProduct`
    /// (WSJT-X-equivalent). Embedded callers select
    /// `NormalizedMinSum { alpha: 0.75 }` to trade ~0.1 dB threshold
    /// for substantially faster decode on f32 / fixed-point math.
    pub bp_kind: BpKind,
    /// Override for the Fano sequential decoder's per-information-bit
    /// cycle budget. `None` = codec-supplied default. WSJT-X's own
    /// `jt9_decode.f90:84-101` ladder is `limit=5000` (base/`-d1`) →
    /// `10000` (`-d2`) → `30000` (`-d3`) → `100000` ("Decode Again");
    /// JT9's [`crate::jt9::decode::Jt9Depth`] exposes the same four
    /// tiers.
    pub max_cycles_per_bit: Option<u64>,
}

impl<'a> Default for FecOpts<'a> {
    fn default() -> Self {
        Self {
            bp_max_iter: 30,
            ap_mag_scale: 1.01,
            osd_depth: 0,
            osd_snapshots: 2,
            ap_mask: None,
            verify_info: None,
            bp_kind: BpKind::SumProduct,
            max_cycles_per_bit: None,
        }
    }
}

/// Seals [`FecCodec`] against downstream implementors (issue #198).
/// `pub(crate)` — visible anywhere in this crate (every implementor
/// lives in a different module) but unnameable outside it.
pub(crate) mod sealed {
    pub trait Sealed {}
}

/// Result of a successful FEC decode.
#[derive(Clone, Debug)]
pub struct FecResult {
    /// Hard-decision information bits (length = `FecCodec::K`).
    pub info: Vec<u8>,
    /// Number of hard-decision errors corrected (for quality metric).
    pub hard_errors: u32,
    /// Iterations consumed (0 if N/A).
    pub iterations: u32,
}

/// Forward-error-correction codec: maps `K` information bits ↔ `N` codeword
/// bits.
///
/// Implementors MUST be `Default`-constructible so generic pipeline code can
/// obtain an instance via `P::Fec::default()` without plumbing state.
/// Stateless codecs (matrices in `const` / `static`) are the common case.
///
/// # Symbol granularity
///
/// The trait surface speaks in **bits**: `&[u8]` info / codeword, `&[f32]`
/// bit-LLRs, `K` and `N` counted in bits. Non-binary codes (Q65's QRA over
/// GF(2⁶), JT65's RS over GF(2⁶)) implement this surface by packing /
/// unpacking bits ↔ symbols inside their own `encode`, and by using a
/// private symbol-level decode path that lives outside `decode_soft`. In
/// particular [`crate::q65::Q65Fec::decode_soft`] returns `None` by design —
/// the real Q65 decode runs over GF(64) probability vectors via
/// [`crate::fec::qra::Q65Codec`] and is invoked from
/// `crate::q65::DecodeRequest`/[`crate::q65::decode_candidate`], not through
/// this trait.
///
/// Counting `K` / `N` in bits keeps the cross-protocol invariant
/// `FecCodec::N ≤ N_DATA × BITS_PER_SYMBOL` (pinned in
/// `tests/protocol_invariants.rs::assert_codec_consistency`) meaningful for
/// both binary (LDPC, conv) and non-binary (RS, QRA) codes.
///
/// Sealed (issue #198, pre-0.8.0 public-API review): `decode_soft` is
/// f32-hardcoded today, which blocks fixed-point BP from ever running
/// through the generic pipeline for FT4/FST4/MSK144 (FT8 only gets it
/// via its own separate bespoke engine, which bypasses this trait
/// entirely). Generic-izing the signature (`decode_soft<T: LlrScalar>`)
/// is future work with its own numerical-verification cost; sealing
/// now means that redesign can land as a signature change on the
/// existing implementors (`Ldpc174_91`, `Ldpc240_101`, `Ldpc128_90`,
/// `ConvFano`, `ConvFano232`, `Rs63_12`, `Q65Fec`) without being a
/// breaking change for any
/// downstream implementor, since none can exist — `sealed::Sealed` is
/// private to this crate.
pub trait FecCodec: sealed::Sealed + Default + 'static {
    /// Codeword length, in **bits** (regardless of the underlying symbol
    /// alphabet — see "Symbol granularity" above).
    const N: usize;

    /// Information-bit length.
    const K: usize;

    /// Systematic encode: `info.len() == K`, `codeword.len() == N`. The first
    /// `K` bits of `codeword` must equal `info` (systematic form).
    /// Non-binary codes pack bits into their native symbols internally.
    fn encode(&self, info: &[u8], codeword: &mut [u8]);

    /// Soft-decision decode from log-likelihood ratios.
    ///
    /// `llr.len() == N`. On success returns the `K` information bits plus
    /// decoder statistics. On failure returns `None`.
    ///
    /// Non-binary codes whose natural decode operates on symbol-level
    /// probability vectors (Q65) MAY return `None` unconditionally and
    /// expose their real decode through a protocol-specific entry point.
    fn decode_soft(&self, llr: &[f32], opts: &FecOpts) -> Option<FecResult>;
}

/// `Fec` codecs with a pooled-scratch `decode_soft` sibling (perf
/// review: `engine::pipeline::process_candidate_basic_impl`'s LLR/OSD
/// staircase calls `decode_soft` up to 15× per FST4 candidate, 12× for
/// FT4, each allocating ~9 fresh `Vec`s internally with no pooling —
/// the same shape of problem `fec::ldpc::bp::BpScratch`/issue #199/#201
/// already fixed for FT8's own `NormalizedMinSum` kernel, just never
/// ported to the generic pipeline or to the `SumProduct` kernel
/// [`FecOpts::default`] actually selects). Not on the sealed
/// [`FecCodec`] itself — that would force a `Scratch` type onto
/// `Q65Fec`/`ConvFano`/`Ldpc128_90` too, none of which want LDPC BP
/// scratch. Implemented for `Ldpc174_91`/`Ldpc240_101`
/// (`crate::fec::ldpc`/`crate::fec::ldpc240_101`) only — the two `Fec`
/// types `Ft4` and every FST4 sub-mode actually use. Lives next to
/// [`FecCodec`] (not in `engine::pipeline`, where it's consumed) so
/// its implementors — `fec::ldpc`/`fec::ldpc240_101` — don't need a
/// new dependency on `engine::pipeline`, only their existing one on
/// this module.
///
/// Crate-private (#693): the `where Self::Fec: BpPooledFec` bound of
/// `GenericPipelineProtocol` needs it, and no caller names it. Reopened only
/// through `mfsk_core::__internal::protocol` for the crate's own tests.
///
/// It has a real method (`decode_soft_pooled`), so under a feature set with no
/// protocol that reaches the generic pipeline (`--no-default-features`,
/// `--features wspr`) nothing calls it, hence the `dead_code` allowance.
pub(crate) use bp_pooled::BpPooledFec;

// Declared `pub` inside a crate-private module, so `__internal` can re-export it
// under `internal-testing` while it stays unnameable outside the crate otherwise
// (#693; the lint behind `GenericPipelineProtocol`'s bound compares nominal
// visibility, so no `private_bounds` warning either).
#[cfg_attr(not(feature = "internal-testing"), allow(dead_code))]
pub(crate) mod bp_pooled {
    use super::{FecCodec, FecOpts, FecResult};

    pub trait BpPooledFec: FecCodec {
        /// Reusable working memory for [`Self::decode_soft_pooled`] —
        /// concretely `fec::ldpc::bp::BpScratch` for both current
        /// implementors.
        type Scratch: Default;

        /// [`FecCodec::decode_soft`] with caller-provided scratch, reused
        /// across every call for one candidate instead of reallocated per
        /// call.
        fn decode_soft_pooled(
            &self,
            llr: &[f32],
            opts: &FecOpts,
            scratch: &mut Self::Scratch,
        ) -> Option<FecResult>;
    }
}

// ──────────────────────────────────────────────────────────────────────────
// Message codec
// ──────────────────────────────────────────────────────────────────────────

/// Human-facing message payload codec (callsigns, grids, reports, free text).
///
/// Operates on the FEC-decoded information bits (`PAYLOAD_BITS` wide, NOT
/// including any CRC protecting them — callers handle the CRC layer).
///
/// Unlike `FecCodec`, this trait is an acceptable place for `dyn` when the
/// caller juggles heterogeneous protocols at runtime (FFI, CLI dump tools):
/// message unpacking is a cold path relative to DSP/FEC inner loops.
pub trait MessageCodec: Default + 'static {
    /// Decoded high-level representation returned by `unpack`.
    type Unpacked;

    /// Number of information bits consumed by `pack` / produced by `unpack`.
    const PAYLOAD_BITS: u32;

    /// CRC width guarding the payload during transmission (0 if the FEC itself
    /// provides all error detection, as with JT65 Reed–Solomon).
    const CRC_BITS: u32;

    /// Encode high-level fields to a bit vector of length `PAYLOAD_BITS`.
    /// Returns `None` on encoding failure (invalid callsign format, overflow…).
    fn pack(&self, fields: &MessageFields) -> Option<Vec<u8>>;

    /// Decode a `PAYLOAD_BITS`-long bit vector to the protocol-specific
    /// unpacked representation. `ctx` carries side information such as the
    /// callsign-hash table.
    fn unpack(&self, payload: &[u8], ctx: &DecodeContext) -> Option<Self::Unpacked>;

    /// Verify the integrity of post-FEC info bits. The FEC layer
    /// invokes this when a candidate codeword satisfies parity:
    /// returning `true` accepts the codeword; returning `false`
    /// causes the FEC to keep iterating.
    ///
    /// Default: accept unconditionally — appropriate for codecs whose
    /// message format carries no inline integrity field (the FEC layer
    /// has already enforced parity convergence by the time this is
    /// called).
    ///
    /// CRC-bearing codecs override this. For example,
    /// [`crate::msg::Wsjt77Message`] verifies the CRC-14 stored in
    /// info bits 77..91. The associated-function (no `&self`) shape
    /// keeps the verifier compatible with the function-pointer field
    /// on [`FecOpts::verify_info`].
    fn verify_info(info: &[u8]) -> bool {
        let _ = info;
        true
    }

    /// The transmit-side twin of [`Self::verify_info`]: `info` holds the
    /// `PAYLOAD_BITS` message bits followed by room for the integrity
    /// field (`info.len()` is the FEC's `K`); fill that room so
    /// [`Self::verify_info`] accepts the result. Returns `false` if this
    /// codec has no integrity field of that width.
    ///
    /// Default: nothing to fill, so succeed exactly when there is no
    /// room — the counterpart of `verify_info`'s accept-everything
    /// default.
    fn append_crc(info: &mut [u8]) -> bool {
        info.len() == Self::PAYLOAD_BITS as usize
    }

    /// Judge a message this codec already unpacked.
    ///
    /// The layer below this one is the CRC, and a CRC false positive is
    /// a codeword the decoder converged on that is not the transmitted
    /// one — so its information bits are uniform, and it unpacks to a
    /// syntactically valid message roughly half the time. Returning
    /// `false` here is how a codec refuses one on grounds the bits
    /// cannot express: a callsign whose prefix the ITU never allocated,
    /// an exchange field outside the range its contest defines.
    ///
    /// [`Self::Unpacked`] rather than text, because a rendered message
    /// has to be split back into tokens to ask anything of it and the
    /// split cannot know which token was which field. Judging
    /// `JA1ABC 3Y0Z 6A EMA` that way tests `6A` and `EMA` against a
    /// callsign grammar; judging `JA1ABC PM95 20` tests `PM95` and
    /// `20`. `Wsjt77Message`'s verdict did exactly that and refused
    /// three message types outright for as long as it existed
    /// (issue #383).
    ///
    /// Default: accept unconditionally. Appropriate for codecs whose
    /// own field checks are the whole story, and for any codec whose
    /// messages carry no redundant structure to check.
    /// [`crate::msg::Wsjt77Message`] overrides it.
    ///
    /// **This has no upstream counterpart.** WSJT-X's `ft8b.f90` gates
    /// on `nbadcrc` and `nharderrors` alone; the text filter is
    /// mfsk-core's own, added because this crate's default search is
    /// deeper than upstream's and reaches candidates upstream never
    /// scores. Callers who disagree with the verdict override it per
    /// decoder — see [`crate::decoder::MessageFilter`].
    ///
    /// Associated-function shape (no `&self`) for the same reason
    /// [`Self::verify_info`] has it: the verdict is a property of the
    /// codec, and a function item passes into the policy layer without
    /// an indirection.
    fn is_plausible(message: &Self::Unpacked) -> bool {
        let _ = message;
        true
    }
}

/// Generic input to `MessageCodec::pack` — protocol-specific codecs accept
/// the subset of fields they understand and return `None` for unsupported
/// combinations.
#[derive(Clone, Debug, Default)]
pub struct MessageFields {
    pub call1: Option<String>,
    pub call2: Option<String>,
    pub grid: Option<String>,
    pub report: Option<i32>,
    pub free_text: Option<String>,
}

/// Side information passed to `MessageCodec::unpack`.
///
/// `callsign_hash_table` is an opaque pointer the protocol crate
/// downcasts to its own table type — generic code does not need to know the
/// shape. This keeps `crate::msg` optional at the `mfsk-core` level.
#[derive(Clone, Debug, Default)]
pub struct DecodeContext {
    /// Optional hashed-callsign lookup owned by the caller. Concrete layout is
    /// protocol-defined; interpret via `Any::downcast_ref` inside the codec.
    pub callsign_hash_table: Option<alloc::sync::Arc<dyn core::any::Any + Send + Sync>>,
}

// ──────────────────────────────────────────────────────────────────────────
// Protocol facade
// ──────────────────────────────────────────────────────────────────────────

/// The full protocol description: ties `ModulationParams`, `FrameLayout`, a
/// FEC codec and a message codec together under one trait for ergonomic
/// `<P: Protocol>` bounds.
pub trait Protocol: ModulationParams + FrameLayout + 'static {
    /// How far above the strongest channel observation an AP-locked bit
    /// is clamped — `apmag = max(|llr|) * AP_MAG_SCALE`. See
    /// [`FecOpts::ap_mag_scale`].
    ///
    /// Upstream sets this per protocol: FT8 `1.01` through WSJT-X 2.7
    /// (`ft8b.f90:241`) and `1.1` from 3.0 (`:297`), FT4 `1.1`
    /// (`ft4_decode.f90:327`), FST4 `1.1` (`fst4_decode.f90:418`). It
    /// lives here rather than on the codec because FT8 and FT4 share
    /// `Ldpc174_91`, so the codec cannot tell which protocol it is
    /// serving.
    ///
    /// Defaults to `1.01`, the value both codecs originally hardcoded
    /// (FT8's through 2.7); every protocol whose upstream differs sets
    /// its own, FT8 included.
    const AP_MAG_SCALE: f32 = 1.01;

    /// Length of the forward FFT the decoder takes over the whole slot
    /// — `DownsampleCfg::fft1_size` — or `0` for a protocol that does
    /// not go through the shared two-FFT downsampler (WSPR, JT9, JT65,
    /// Q65, uvpacket all have their own front ends).
    ///
    /// It is here so the registry can publish it, because it is the
    /// number that makes "one call shape for every mode" wrong as a
    /// memory story: FT4 takes 92 160 points and **FST4-300 takes
    /// 4 194 304**, a factor of 45. A C or mobile caller sizing a
    /// buffer, or deciding which modes it can afford to run at all,
    /// could not previously ask.
    ///
    /// The value is written here rather than derived from the
    /// `DownsampleCfg` itself because those consts live behind an FFT
    /// backend feature while this trait does not; a build with
    /// `--features fst4` alone has the protocol and no downsampler.
    /// `tests/registry_fft_size.rs` is what stops the two drifting.
    const DECODE_FFT1_SIZE: u32 = 0;

    /// FEC codec carrying `N_DATA * BITS_PER_SYMBOL` coded bits.
    type Fec: FecCodec;

    /// Message codec consuming the FEC-decoded information bits.
    type Msg: MessageCodec;

    /// What this protocol's Δt search precomputes, if anything.
    ///
    /// `()` for all but FT4, and `()` is not a placeholder: it is the
    /// implementation that holds no tables and answers every lookup
    /// with `None`, so the search builds each `df` on demand — what
    /// every protocol did before FT4 had a reason not to.
    ///
    /// It is an associated type because the alternative was tried and
    /// is what this replaces: `Option<&Ft4CoarsePhasors>` passed to a
    /// second entry point. That put one protocol's concrete type in a
    /// shared signature, and it left the *fine* pass unable to use the
    /// tables at all, since an argument cannot answer for a `df` the
    /// caller has not visited yet. See [`SyncPhasors`].
    type SyncPhasors: SyncPhasors;

    /// Runtime tag used at FFI / WASM boundaries.
    const ID: ProtocolId;
}

/// What the multi-symbol bit metrics do with the data symbols left over when a chunk of data
/// symbols is not a whole number of `nsym`-symbol groups (`engine::llr`).
///
/// FT8's 29-symbol halves leave one symbol at `nsym` = 2 and two at `nsym` = 3. The two WSJT-X
/// code paths differ there, and the choice moves the bit metrics of the last two or three data
/// symbols of each half (1-based bits 79-87 and 166-174 of FT8's 174). The FT8 a7 list decoder
/// (`ft8_a7.f90`, `ft8c.f90`) uses the same loop and follows it:
///
/// - [`LlrTail::ContinueIntoNext`]: the last group starts at the first uncovered symbol and runs on
///   into the following frame symbol, a Costas one in FT8, which is summed in whatever tone it
///   carries. `ft8b.f90`'s `do k=1,29,nsym` with `s2(i)=abs(cs(..,ks)+cs(..,ks+1)+cs(..,ks+2))`.
///   Bits past the end of the chunk are overwritten by the next chunk or dropped past the codeword.
/// - [`LlrTail::OverlapLastData`]: one more group, anchored on the last `nsym` data symbols,
///   overwrites the overlap and fills the tail. `get_ft4_bitmetrics.f90` runs over the whole frame
///   and covers every symbol; this patches the chunk-restricted loop to the same coverage (#18).
///
/// Identity for a chunk that is a multiple of `nsym`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LlrTail {
    /// `ft8b.f90`: the last group continues into the next frame symbol.
    ContinueIntoNext,
    /// `get_ft4_bitmetrics.f90`'s coverage: an overlapping group on the last data symbols.
    OverlapLastData,
}

/// The geometry of the shared coarse-sync front end (`engine::sync`,
/// `engine::llr::symbol_spectra`, the generic decode pipeline): how long each
/// per-symbol FFT is, how often it is taken, and how far the signal is
/// downsampled before fine sync.
///
/// Implemented by the protocols that decode through that front end — FT8,
/// FT4 and the five FST4 sub-modes. JT9, JT65, WSPR, Q65 and uvpacket have
/// their own searches (`jt9/search.rs`, `q65/search.rs`, …) and do not
/// implement it. Until 0.14.0 these three constants sat on
/// [`ModulationParams`] with no default, so those 17 types carried values
/// nothing read, and for JT9 the values contradicted the ones its search
/// actually uses (`NSTEP_PER_SYMBOL` 2 against 4, `NDOWN` 8 against 432); see
/// #419.
pub trait SyncFrontEnd: Protocol {
    /// How the multi-symbol bit metrics (`nsym` > 1) cover the data symbols a chunk cannot
    /// split into whole groups. See [`LlrTail`]. Defaults to the overlap patch every protocol
    /// but FT8 has always had. It is a property of the bit metrics (like `ModulationParams::LLR_*`),
    /// not of the coarse-sync geometry; it lives here because only the protocols that decode through
    /// the shared front end go through `engine::llr`'s sweep.
    const LLR_TAIL: LlrTail = LlrTail::OverlapLastData;
    /// Per-symbol FFT size = `NSPS * NFFT_PER_SYMBOL_FACTOR`.
    /// FT8 = 2 (window is 2·NSPS), FT4 = 4 (window is 4·NSPS) — trade-off
    /// between frequency resolution and time localisation.
    const NFFT_PER_SYMBOL_FACTOR: u32;
    /// Coarse-sync time-step = `NSPS / NSTEP_PER_SYMBOL`.
    /// FT8 = 4 (quarter-symbol resolution), FT4 = 2 (half a symbol).
    const NSTEP_PER_SYMBOL: u32;
    /// Downsample decimation factor: baseband rate = `12 000 / NDOWN` Hz.
    /// FT8 = 60 (→200 Hz), FT4 = 18 (→667 Hz). Proportional to tone spacing.
    const NDOWN: u32;
}

/// Phasor tables a protocol's Δt search reuses instead of evaluating
/// `cos`/`sin` per sample.
///
/// **An associated type rather than an argument.** This started as
/// `Option<&Ft4CoarsePhasors>` threaded through a second entry point,
/// which is why only the coarse pass could reach it: the fine pass is
/// inside the same function and had no way to ask for a `df` the
/// coarse sweep does not visit. One protocol's concrete type in a
/// shared signature, two entry points, and a cache half the search
/// could not use.
///
/// As [[`Protocol::SyncPhasors`]] the question becomes "what does *this*
/// protocol precompute", `()` costs nothing and compiles to the path
/// with no table at all, and both passes ask the same way.
pub trait SyncPhasors: Sized {
    /// Build the set for a search at `ds_rate` over blocks of `n`
    /// samples. Every Costas block is the same length, which is what
    /// lets one table serve all of them.
    fn build(ds_rate: f32, n: usize) -> Self;

    /// The table for `df`, or `None` when this set does not hold it —
    /// the caller then builds one, once, for that `df`.
    fn table_for(&self, df: f32) -> Option<&[num_complex::Complex<f32>]>;
}

/// No tables: every `df` is built on demand, which is what every
/// protocol but FT4 did before this existed and still does.
impl SyncPhasors for () {
    fn build(_ds_rate: f32, _n: usize) -> Self {}

    fn table_for(&self, _df: f32) -> Option<&[num_complex::Complex<f32>]> {
        None
    }
}

#[cfg(test)]
mod protocol_id_tests {
    use super::ProtocolId;

    /// `ProtocolId` is `#[non_exhaustive]` since issue #573, so
    /// `tests/protocol_invariants.rs` — another crate as far as the
    /// compiler is concerned — can no longer match it exhaustively. The
    /// "added a variant and forgot the rest of the wiring" tripwire that
    /// match carried lives here instead, inside the crate, where
    /// exhaustiveness still binds. It fires at compile time, not at run
    /// time: adding a variant without a line here fails to build under
    /// `--all-targets`.
    ///
    /// When it does fire: add the arm, then check the protocol is in
    /// `registry::PROTOCOLS` and in the `expected_distinct` tally in
    /// `tests/protocol_invariants.rs::every_wired_protocol_has_a_unique_protocol_id`.
    #[test]
    fn every_variant_is_accounted_for() {
        fn tag(id: ProtocolId) -> &'static str {
            match id {
                ProtocolId::Ft8 => "Ft8",
                ProtocolId::Ft4 => "Ft4",
                ProtocolId::Ft2 => "Ft2",
                ProtocolId::Fst4 => "Fst4",
                ProtocolId::Jt65 => "Jt65",
                ProtocolId::Jt9 => "Jt9",
                ProtocolId::Wspr => "Wspr",
                ProtocolId::Q65 => "Q65",
                ProtocolId::UvPacket => "UvPacket",
                ProtocolId::Fst4w => "Fst4w",
            }
        }

        // The discriminants are the C ABI's wire values, so pin them here
        // too: a reordering that kept every variant would otherwise pass.
        for (id, want_tag, want_discriminant) in [
            (ProtocolId::Ft8, "Ft8", 0u8),
            (ProtocolId::Ft4, "Ft4", 1),
            (ProtocolId::Ft2, "Ft2", 2),
            (ProtocolId::Fst4, "Fst4", 3),
            (ProtocolId::Jt65, "Jt65", 4),
            (ProtocolId::Jt9, "Jt9", 5),
            (ProtocolId::Wspr, "Wspr", 6),
            (ProtocolId::Q65, "Q65", 7),
            (ProtocolId::UvPacket, "UvPacket", 8),
            (ProtocolId::Fst4w, "Fst4w", 9),
        ] {
            assert_eq!(tag(id), want_tag);
            assert_eq!(id as u8, want_discriminant, "{want_tag} discriminant");
        }
    }
}
