//! A Priori (AP) hint for WSJT 77-bit message payloads.
//!
//! Known parts of the message (callsigns, grid, report) are converted to
//! their packed bit representation and marked as "locked" so a downstream
//! FEC decoder can clamp those LLRs to a high-confidence value. AP hints
//! typically drop the decode threshold by a few dB when the caller knows
//! the expected message format (e.g. "CQ from a specific DX call", or
//! "RRR/RR73/73 as part of a QSO exchange").
//!
//! The 77-bit bit layout is shared across FT8, FT4, FT2 and FST4 — all WSJT
//! Type-1 messages use the same `call1 / call2 / grid-or-report / i3` field
//! positions — so `ApHint` lives in the protocol-agnostic message layer.

use alloc::string::{String, ToString};
use alloc::vec;
use alloc::vec::Vec;

use super::wsjt77::{
    Pack77Error, Pack77Options, has_rp_suffix, pack_grid4, pack28, pack77_message,
};
use crate::engine::MessageCodec;

/// Marker trait for `MessageCodec`s whose information-bit layout matches the
/// 77-bit Wsjt77 family field positions (call1 at 0..28, call2 at 29..57,
/// grid at 58..73, message-type i3 at 74..76). Used to gate the
/// callsign/grid-based [`ApHint`] AP path to compatible protocols.
///
/// Implementing this trait is an assertion that the codec's bit layout is
/// byte-for-byte equivalent to [`crate::msg::Wsjt77Message`] for the first 77
/// bits — the AP module reads / writes those positions directly. Codecs with
/// different layouts (e.g. byte-oriented packet codecs whose first bits
/// encode a length field rather than a callsign hash) must NOT implement
/// this trait; they need their own AP design.
///
/// Sealed: only the `mfsk-core` crate may implement.
pub trait WsjtApCompatible: MessageCodec + sealed::Sealed {}

mod sealed {
    pub trait Sealed {}
}

impl sealed::Sealed for super::Wsjt77Message {}
impl WsjtApCompatible for super::Wsjt77Message {}

#[cfg(feature = "q65")]
impl sealed::Sealed for super::Q65Message {}
#[cfg(feature = "q65")]
impl WsjtApCompatible for super::Q65Message {}

/// Which a-priori hypotheses a decode may try, by the pass id each carries
/// (5 `MyCall ??? ???`, 6 the hint as supplied, 7 `CQ DxCall`, 8 both calls,
/// 9 / 10 / 11 both calls and `RRR` / `RR73` / `73`, 12 the blind `CQ`, 13 a whole expected
/// message, FT8 only).
///
/// Upstream chooses its `iaptype`s from where the QSO stands
/// (`naptypes(nQSOProgress, ...)`, `ft8b.f90:55-70`), so a hint can name
/// both calls and still allow only some of what they would lock. The
/// default allows everything, which is what a hint without a mask always
/// meant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ApPassMask(u16);

impl ApPassMask {
    /// Every pass.
    pub const ALL: ApPassMask = ApPassMask(u16::MAX);
    /// No pass: AP off.
    pub const NONE: ApPassMask = ApPassMask(0);

    /// Only the passes in `ids`.
    pub fn only(ids: &[u8]) -> Self {
        ApPassMask(ids.iter().fold(0u16, |m, &i| m | (1 << (i & 15))))
    }

    pub fn allows(self, pass_id: u8) -> bool {
        self.0 & (1 << (pass_id & 15)) != 0
    }
}

impl Default for ApPassMask {
    fn default() -> Self {
        Self::ALL
    }
}

/// A Priori information to bias decoding.
#[derive(Debug, Clone, Default)]
#[non_exhaustive]
pub struct ApHint {
    /// Which hypotheses may run; see [`ApPassMask`]. Default: all.
    pub allow: ApPassMask,
    /// The token of the blind `CQ` hypothesis (`CQ`, `CQ TEST`, `CQ FD`,
    /// `CQ RU`, `CQ WW`: upstream's `mcq*` tables by contest). `None` is `CQ`.
    pub cq: Option<String>,
    /// The other station's locator, kept for FT8's a8 list decoder
    /// (`ft8_a8d.f90`). Not locked: `iaptype` 3 locks 58 bits and no more.
    pub his_grid: Option<String>,
    /// Known first callsign (e.g. "CQ", "JA1ABC", "JA1ABC/P"). Locks message bits 0–28; a trailing `/P`
    /// (type 2) or `/R` (type 1) is the flag bit and the message type, not part of the 28 bits. A call
    /// that has no 28 bits (`/1`, a compound call) gets the messages such a station is sent, as hashes
    /// (FT8 passes 5, 8, 9..=11). Prefer [`try_with_call1`](Self::try_with_call1), which refuses a call
    /// that locks nothing.
    pub call1: Option<String>,
    /// Known second callsign (e.g. "3Y0Z", "K1ABC/P"). Locks message bits 29–57, as `call1` does. One
    /// suffix kind per message: `/R` on one call and `/P` on the other locks neither. A call with no 28
    /// bits locks nothing here. Prefer [`try_with_call2`](Self::try_with_call2).
    pub call2: Option<String>,
    /// Known grid locator (e.g. "PM95"). Locks bits 58–73.
    pub grid: Option<String>,
    /// Known response token: "RRR", "RR73", or "73". Locks bits 58–73; anything else (a numeric report)
    /// locks nothing. Prefer [`try_with_report`](Self::try_with_report).
    pub report: Option<String>,
    /// Whole expected messages, one pass each (pass 13), added by `with_message` (crate-internal in
    /// this release; the crate's tests reach it through `__internal::ap`). FT8 only.
    pub(crate) messages: Vec<Locked77>,
    /// The single message this hint's `build_bits` locks, set on the per-pass copy
    /// `msg::pipeline_ap::ap_passes` makes of a [`messages`](Self::messages) entry.
    pub(crate) locked: Option<Locked77>,
}

/// The suffix of a call that a type 1 (`/R`) or type 2 (`/P`) message carries as the flag bit after its
/// 28 bits (`ipa` / `ipb`), not in them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ApSuffix {
    /// No suffix: the flag bit is 0.
    None = 0,
    /// `/R`: the flag bit is 1, and the message is a type 1 one.
    R = 1,
    /// `/P`: the flag bit is 1, and the message is a type 2 one.
    P = 2,
}

/// `call` without its trailing `/R` or `/P` (one, on a call longer than 3 characters: the test of
/// `stdcall_suffix`, [`has_rp_suffix`]), and which it was.
fn split_suffix(call: &str) -> (&str, ApSuffix) {
    let c = call.trim();
    if has_rp_suffix(c) {
        let (base, tail) = c.split_at(c.len() - 2);
        return (
            base,
            if tail == "/R" {
                ApSuffix::R
            } else {
                ApSuffix::P
            },
        );
    }
    (c, ApSuffix::None)
}

/// A call an a-priori lock can hold in its 28 bits: a standard call, with or without one `/R` or `/P`,
/// or a token `pack28` packs (`CQ`, `DE`, `QRZ`, a directed CQ). Parsed once, `Copy`, 4 bytes, so the
/// boards' fixed-size QSO context (`ft8::decode_block::ApContext`) and the host's [`ApHint`] lock it
/// from the same value. A call with no 28 bits (`/1`, compound, `<hashed>`) is not one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ApCall(u32);

impl ApCall {
    /// `call` as a lockable call, or `None` (empty, or no 28 bits).
    pub fn parse(call: &str) -> Option<Self> {
        let (base, suffix) = split_suffix(call);
        if base.is_empty() {
            return None;
        }
        Some(Self(pack28(base)? | (suffix as u32) << 28))
    }

    /// `pack28` of the call without its suffix.
    pub const fn n28(self) -> u32 {
        self.0 & 0x0FFF_FFFF
    }

    /// The call's `/R` or `/P`.
    pub const fn suffix(self) -> ApSuffix {
        match self.0 >> 28 {
            1 => ApSuffix::R,
            2 => ApSuffix::P,
            _ => ApSuffix::None,
        }
    }

    /// The call's 29 bits in message order, the 28 bits and then the flag: bit `28 - i` of the result
    /// is message bit `start + i`.
    pub const fn bits29(self) -> u32 {
        self.n28() << 1 | (self.suffix() as u32 != 0) as u32
    }

    /// The `i3` of a message that holds these calls: 2 if one is `/P`, else 1; `None` for `/R` beside
    /// `/P` (no type 1 or 2 message holds both).
    pub const fn message_type(a: Option<ApCall>, b: Option<ApCall>) -> Option<u8> {
        let sa = match a {
            Some(c) => c.suffix() as u8,
            None => 0,
        };
        let sb = match b {
            Some(c) => c.suffix() as u8,
            None => 0,
        };
        match (sa, sb) {
            (1, 2) | (2, 1) => None,
            (2, _) | (_, 2) => Some(2),
            _ => Some(1),
        }
    }
}

/// Whether `build_bits` can lock `call` ([`ApCall::parse`]). What the QSO context asks before it hands a
/// call to the hint.
#[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))]
pub(crate) fn lockable_call(call: &str) -> bool {
    ApCall::parse(call).is_some()
}

/// Why a fallible [`ApHint`] builder refused its argument.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ApHintError {
    /// The call locks nothing: empty, or with no 28 bits where only 28 bits can be locked (a second
    /// call), or not even hashable (a first call).
    Call,
    /// `/R` on one call and `/P` on the other: no message holds both, so neither would be locked.
    Suffixes,
    /// Not `RRR`, `RR73` or `73`: the only tails a hint locks (a numeric report is not known ahead).
    Report,
}

impl core::fmt::Display for ApHintError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            ApHintError::Call => "the call cannot be locked",
            ApHintError::Suffixes => "a /R call and a /P call are in no one message",
            ApHintError::Report => "the report is none of RRR, RR73, 73",
        })
    }
}

impl core::error::Error for ApHintError {}

/// An expected message as the bits it locks: `mask[i] == 1` where bit `i` of the 77 is known,
/// `values[i]` its value. Built once by `ApHint::with_message`, so the decoder does not pack
/// the text again for every candidate.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Locked77 {
    pub(crate) mask: [u8; 77],
    pub(crate) values: [u8; 77],
}

impl Locked77 {
    /// Whether a decoded 77-bit message agrees with every locked bit.
    #[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))] // only FT8's pass 13 validator reads it
    pub(crate) fn holds(&self, msg77: &[u8]) -> bool {
        msg77.len() >= 77 && (0..77).all(|i| self.mask[i] == 0 || msg77[i] & 1 == self.values[i])
    }
}

impl ApHint {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn with_call1(mut self, call: &str) -> Self {
        self.call1 = Some(call.to_string());
        self
    }
    pub fn with_call2(mut self, call: &str) -> Self {
        self.call2 = Some(call.to_string());
        self
    }
    pub fn with_grid(mut self, grid: &str) -> Self {
        self.grid = Some(grid.to_string());
        self
    }
    pub fn with_report(mut self, rpt: &str) -> Self {
        self.report = Some(rpt.to_string());
        self
    }
    pub fn with_allow(mut self, allow: ApPassMask) -> Self {
        self.allow = allow;
        self
    }
    pub fn with_cq(mut self, token: &str) -> Self {
        self.cq = Some(token.to_string());
        self
    }
    pub fn with_his_grid(mut self, grid: &str) -> Self {
        self.his_grid = Some(grid.to_string());
        self
    }

    /// [`with_call1`](Self::with_call1), refusing a call that would lock nothing: one with neither 28
    /// bits ([`ApCall::parse`]) nor a hash a message can carry, or one whose `/R` / `/P` contradicts
    /// the second call's.
    ///
    /// # Errors
    /// [`ApHintError::Call`] or [`ApHintError::Suffixes`]; the hint is dropped.
    pub fn try_with_call1(self, call: &str) -> Result<Self, ApHintError> {
        let c = ApCall::parse(call);
        if c.is_none() && !Self::first_call_usable(call) {
            return Err(ApHintError::Call);
        }
        let other = self.call2.as_deref().and_then(ApCall::parse);
        if ApCall::message_type(c, other).is_none() {
            return Err(ApHintError::Suffixes);
        }
        Ok(self.with_call1(call))
    }

    /// [`with_call2`](Self::with_call2), refusing a call with no 28 bits ([`ApCall::parse`]: a `/1` or
    /// compound second call locks nothing) or one whose `/R` / `/P` contradicts the first call's.
    ///
    /// # Errors
    /// [`ApHintError::Call`] or [`ApHintError::Suffixes`]; the hint is dropped.
    pub fn try_with_call2(self, call: &str) -> Result<Self, ApHintError> {
        let c = ApCall::parse(call).ok_or(ApHintError::Call)?;
        let other = self.call1.as_deref().and_then(ApCall::parse);
        if ApCall::message_type(other, Some(c)).is_none() {
            return Err(ApHintError::Suffixes);
        }
        Ok(self.with_call2(call))
    }

    /// [`with_report`](Self::with_report), refusing anything but `RRR`, `RR73` and `73`.
    ///
    /// # Errors
    /// [`ApHintError::Report`]; the hint is dropped.
    pub fn try_with_report(self, rpt: &str) -> Result<Self, ApHintError> {
        match rpt.trim() {
            r @ ("RRR" | "RR73" | "73") => Ok(self.with_report(r)),
            _ => Err(ApHintError::Report),
        }
    }

    /// Expect this whole message, in the text a transmitter would send. It is tried as pass 13 and
    /// locks every bit the text fixes, so it reaches what `call1` / `call2` cannot: a `/P`, `/1` or
    /// other non-standard call, and a `<hashed>` call (`"JA1ABC/1 <K1ABC> RR73"`).
    ///
    /// `???` stands for a word that is not known, in a three-word message only: `"<JA1ABC/1> K1ABC ???"`
    /// locks the two calls and the message type but not the report, `"??? K1ABC RR73"` locks the second
    /// call and the tail. The bits of a message that is not fully known are those of the text with the
    /// unknown word filled in (`ZZ1ZZZ` for a call, `-15` for the third word, as `ft8apsetvar.f90`
    /// does), minus that word's bits; the message type stays locked.
    ///
    /// Call it once per message to try (`ft8bvar.f90` tries `RRR`, `73` and `RR73` apart). A lock of
    /// more than 32 bits runs only near the QSO frequency (`rx_freq_hz`, 50 Hz), one of 32 bits
    /// (`<MyCall> ??? ???`) anywhere, as `ft8b.f90` does `MyCall ??? ???`. FT8 only: FT4, FST4 and Q65
    /// do not read the messages of a hint. A divergence
    /// from WSJT-X's standard decoder, which skips AP for a non-standard MyCall (`ft8b.f90:333`); the
    /// shape follows the multithreaded decoder's templates (`ft8apsetvar.f90`, `ft8bvar.f90`
    /// iaptype 35/36 and 40..=44, v3.3.0-beta13).
    ///
    /// # Errors
    /// [`Pack77Error::NotEncoded`] when the text does not pack to a structured message, falls to free
    /// text, has a `???` that cannot be filled in (anything but a type 1 or 2 message), or leaves fewer
    /// than 32 bits locked (`??? ??? ???`, `??? ??? RR73`: not even one whole call).
    ///
    /// Crate-internal in this release: the public way to name such a call is `call1` / `call2` (#793
    /// review). The crate's tests reach it through `__internal::ap::with_message`.
    #[cfg_attr(not(any(test, feature = "internal-testing")), allow(dead_code))]
    pub(crate) fn with_message(mut self, text: &str) -> Result<Self, Pack77Error> {
        self.messages.push(locked_of_message(text)?);
        Ok(self)
    }

    /// AP off: a hint that allows no pass and locks nothing.
    pub fn off() -> Self {
        Self::default().with_allow(ApPassMask::NONE)
    }

    /// The blind-CQ hypothesis this hint allows, if any: a hint-less decode
    /// (`None`) has always tried plain `CQ`; a hint says which token, or
    /// that it may not.
    pub fn blind_cq(hint: Option<&ApHint>) -> Option<ApHint> {
        let token = match hint {
            None => "CQ",
            Some(h) if h.allow.allows(12) => h.cq.as_deref().unwrap_or("CQ"),
            Some(_) => return None,
        };
        Some(ApHint::new().with_call1(token))
    }

    /// True if the hint locks a call: `call1` or `call2` has 28 bits ([`ApCall::parse`]), or `call1` is a
    /// call such a hint carries as a hash; and not `/R` beside `/P`. A hint whose calls lock nothing is
    /// not "information": its passes would lock the 3 type bits alone, band-wide.
    ///
    /// Whole messages (pass 13) are not counted: only FT8's pass 13 reads them, and every other reader
    /// of this (FT4, FST4, Q65) must see the hint it always did.
    pub fn has_info(&self) -> bool {
        let c1 = self.call1.as_deref().and_then(ApCall::parse);
        let c2 = self.call2.as_deref().and_then(ApCall::parse);
        if c1.is_some() && c2.is_some() {
            return ApCall::message_type(c1, c2).is_some();
        }
        c1.is_some() || c2.is_some() || self.hashed_first_call().is_some()
    }

    /// Build the `(mask, bit_values)` bit vectors of length `n_codeword` for
    /// a downstream FEC codec. Bits 0–76 (the message payload) are populated
    /// from the hint fields; bits 77..N are left unmasked.
    ///
    /// `mask[i] == 1` means bit `i` is AP-locked; `values[i]` is the target
    /// bit value (0 or 1). The FEC codec clamps its LLR at these positions
    /// to `±apmag` accordingly.
    pub fn build_bits(&self, n_codeword: usize) -> (Vec<u8>, Vec<u8>) {
        let mut mask = vec![0u8; n_codeword];
        let mut values = vec![0u8; n_codeword];

        if let Some(l) = &self.locked {
            let n = 77.min(n_codeword);
            mask[..n].copy_from_slice(&l.mask[..n]);
            values[..n].copy_from_slice(&l.values[..n]);
            return (mask, values);
        }

        // A call's `/R` (type 1) or `/P` (type 2) is the flag bit after its 28 bits, and which of the two
        // it is is the message type: one kind per message. Two different kinds name no message, so
        // neither call is locked then (`stdcall_suffix` and `ft8apset` treat a call with a suffix as
        // standard in the lists; here the suffix is what `pack77` sends).
        let (c1, c2) = (
            self.call1.as_deref().and_then(ApCall::parse),
            self.call2.as_deref().and_then(ApCall::parse),
        );
        let i3 = ApCall::message_type(c1, c2);

        // Write a call's 28 bits and its suffix flag (`ipa` / `ipb`) starting at `start`.
        let mut set_call_bits = |call: Option<ApCall>, start: usize| {
            if let Some(c) = call {
                let b = c.bits29();
                for i in 0..29 {
                    mask[start + i] = 1;
                    values[start + i] = ((b >> (28 - i)) & 1) as u8;
                }
            }
        };

        let locks_a_call = i3.is_some() && (c1.is_some() || c2.is_some());
        if locks_a_call {
            set_call_bits(c1, 0);
            set_call_bits(c2, 29);
        }

        // Bits 58–73: grid or response field (15-bit value + 1-bit ir flag).
        if let Some(ref grid) = self.grid
            && let Some(igrid) = pack_grid4(grid)
        {
            mask[58] = 1;
            values[58] = 0; // ir=0
            for i in 0..15 {
                let bit = ((igrid >> (14 - i)) & 1) as u8;
                mask[59 + i] = 1;
                values[59 + i] = bit;
            }
        }
        if let Some(ref rpt) = self.report {
            // RRR / RR73 / 73 are `MAXGRID4 + 2` / `+ 3` / `+ 4`. Since WSJT-X
            // v3.3.0-beta3 (2c1b22b6c) that is what `pack77` sends for a non-CQ
            // message, and what `ft8b.f90` `mrr73` and `q65_ap.f90` `mrr73`
            // (`PACK77_TYPE1_RR73_TAIL`) lock, and what the iaptype-6 `apbits` of
            // `fst4_decode.f90` and `ft4_decode.f90` (a packed `MyCall HisCall
            // RR73`) lock. FT4's own `mrr73` data table is unused upstream.
            // Up to 3.2 RR73 went out as the grid RR73 (32373); #464 locked that,
            // and before it this locked `MAXGRID4 + 3` for a pattern nobody sent.
            let igrid_val: Option<u32> = match rpt.as_str() {
                "RRR" => Some(32_400 + 2),
                "RR73" => Some(32_400 + 3),
                "73" => Some(32_400 + 4),
                _ => None,
            };
            if let Some(igrid) = igrid_val {
                mask[58] = 1;
                values[58] = 0;
                for i in 0..15 {
                    let bit = ((igrid >> (14 - i)) & 1) as u8;
                    mask[59 + i] = 1;
                    values[59 + i] = bit;
                }
            }
        }

        // Lock the message type when any call is known: i3 = 001 (type 1) or, for a `/P` call, 010
        // (type 2).
        if let Some(i3) = i3
            && locks_a_call
        {
            mask[74] = 1;
            mask[75] = 1;
            mask[76] = 1;
            values[74] = 0;
            values[75] = (i3 == 2) as u8;
            values[76] = (i3 == 1) as u8;
        }

        (mask, values)
    }

    /// The first call, when `build_bits` can lock no 28 bits of it but a hash can: a `/1`, a compound or
    /// any non-standard call that `pack77` sends hashed (`<MyCall>`, 22 bits) or in full (type 4). Only
    /// beside a second call that is lockable or absent: two calls with no 28 bits have no message.
    #[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))]
    fn hashed_first_call(&self) -> Option<&str> {
        let c1 = self.call1.as_deref()?.trim();
        if lockable_call(c1) || self.call2.as_deref().is_some_and(|c2| !lockable_call(c2)) {
            return None;
        }
        locked_of_message(&alloc::format!("<{c1}> ??? ???"))
            .ok()
            .map(|_| c1)
    }

    /// Whether the hint's first call is usable at all: lockable, or hashable (see `hashed_first_call`).
    #[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))]
    pub(crate) fn first_call_usable(call: &str) -> bool {
        lockable_call(call) || Self::new().with_call1(call).hashed_first_call().is_some()
    }

    /// `MyCall ??? ???`, pass 5: the first call alone. `None` for a first call that is hashed, which
    /// [`hashed_passes`](Self::hashed_passes) carries with the rest.
    #[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))]
    pub(crate) fn first_call_pass(&self) -> Option<ApHint> {
        let c1 = self.call1.as_deref()?;
        (self.hashed_first_call().is_none()).then(|| ApHint::new().with_call1(c1))
    }

    /// The passes of a hint whose first call is a hash (`hashed_first_call`): the messages a station
    /// with a non-standard call is sent, as `ft8apsetvar.f90` builds them (`apsymmyns1`, `apsymmyns2`,
    /// `apsymmynsrrr` / `rr73` / `73`), under the pass ids the lockable forms carry: 5 `<MyCall> ??? ???`,
    /// 8 `<MyCall> DxCall ???` (type 1: only a type 1 message has a report), 9 / 10 / 11
    /// `MyCall <DxCall> RRR / RR73 / 73` (type 4: the full call and the hash of the other). A form that
    /// does not pack is left out.
    #[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))]
    pub(crate) fn hashed_passes(&self) -> Option<Vec<(ApHint, u8)>> {
        let c1 = self.hashed_first_call()?;
        let mut passes = Vec::new();
        let mut add = |text: String, id: u8| {
            if let Ok(l) = locked_of_message(&text) {
                passes.push((
                    ApHint {
                        locked: Some(l),
                        ..ApHint::new()
                    },
                    id,
                ));
            }
        };
        if let Some(c2) = self.call2.as_deref().map(str::trim) {
            for (tail, id) in [("RRR", 9u8), ("RR73", 10), ("73", 11)] {
                add(alloc::format!("{c1} <{c2}> {tail}"), id);
            }
            add(alloc::format!("<{c1}> {c2} ???"), 8);
        }
        add(alloc::format!("<{c1}> ??? ???"), 5);
        Some(passes)
    }

    /// The hints of the passes `messages` ask for: this hint with one message each, as pass 13.
    #[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))] // only FT8's pass 13 reads it
    pub(crate) fn message_passes(&self) -> impl Iterator<Item = ApHint> + '_ {
        self.messages.iter().map(|l| ApHint {
            locked: Some(l.clone()),
            ..ApHint::new()
        })
    }

    /// Number of AP-locked message bits (informational; callers use it to
    /// scale per-pass confidence thresholds).
    pub fn locked_bits(&self, n_codeword: usize) -> usize {
        let (mask, _) = self.build_bits(n_codeword);
        mask.iter().filter(|&&m| m != 0).count()
    }
}

/// The bits [`ApHint::with_message`] locks for `text`.
fn locked_of_message(text: &str) -> Result<Locked77, Pack77Error> {
    let words: Vec<&str> = text.split_whitespace().collect();
    let unknown: Vec<usize> = (0..words.len()).filter(|&i| words[i] == "???").collect();
    // The text to pack, with each unknown word filled in.
    let mut filled: Vec<&str> = words.clone();
    for &i in &unknown {
        filled[i] = if i == 2 { "-15" } else { "ZZ1ZZZ" };
    }
    if !unknown.is_empty() && words.len() != 3 {
        return Err(Pack77Error::NotEncoded);
    }
    let packed = pack77_message(&filled.join(" "), &Pack77Options::new())?;
    // Free text (`i3 = 0, n3 = 0`) fixes nothing a receiver could rely on.
    if packed.i3 == 0 && packed.n3 == 0 {
        return Err(Pack77Error::NotEncoded);
    }
    // A `???` is a type 1 or 2 word: the filled-in text must have packed as one.
    if !unknown.is_empty() && !matches!(packed.i3, 1 | 2) {
        return Err(Pack77Error::NotEncoded);
    }
    let mut mask = [1u8; 77];
    for &i in &unknown {
        // call 1 (with its `/R` flag), call 2 (with its `/P` flag), grid / report (with `ir`).
        let range = match i {
            0 => 0..29,
            1 => 29..58,
            _ => 58..74,
        };
        for b in range {
            mask[b] = 0;
        }
    }
    // At least one whole word besides the type: below 32 bits (`<MyCall> ??? ???`, the call and the
    // type, is the least ft8var tries) a lock is another blind pass with a loose validator.
    if mask.iter().filter(|&&m| m == 1).count() < 32 {
        return Err(Pack77Error::NotEncoded);
    }
    Ok(Locked77 {
        mask,
        values: packed.bits,
    })
}

#[cfg(test)]
mod message_tests {
    use super::*;
    use crate::msg::wsjt77::pack77_message;

    fn locked(text: &str) -> Locked77 {
        ApHint::new()
            .with_message(text)
            .unwrap()
            .messages
            .pop()
            .unwrap()
    }

    fn bits_of(text: &str) -> [u8; 77] {
        pack77_message(text, &Pack77Options::new()).unwrap().bits
    }

    fn locked_range(l: &Locked77) -> Vec<usize> {
        (0..77).filter(|&i| l.mask[i] == 1).collect()
    }

    /// A message with every word known locks all 77 bits, to what `pack77` sends: a type 4
    /// message (`JA1ABC/1` is not a standard call, so `K1ABC` goes in as a hash).
    #[test]
    fn a_whole_message_locks_what_pack77_packs() {
        for text in [
            "JA1ABC/1 <K1ABC> RR73",
            "JA1ABC/1 <K1ABC> RRR",
            "JA1ABC/1 <K1ABC> 73",
            "<JA1ABC/1> K1ABC RR73",
            "K1ABC JA1XYZ -10",
        ] {
            let l = locked(text);
            assert_eq!(locked_range(&l), (0..77).collect::<Vec<_>>(), "{text}");
            assert_eq!(l.values, bits_of(text), "{text}");
        }
        assert_eq!(bits_of("JA1ABC/1 <K1ABC> RR73")[74..], [1, 0, 0], "i3 = 4");
    }

    /// `???` takes its word's bits out of the lock and leaves the message type in: the two
    /// calls of `ft8apsetvar.f90`'s iaptype 41 (`<MyCall> DxCall ???`), the tail and the second
    /// call of 35 / 36 (`??? DxCall RR73`).
    #[test]
    fn an_unknown_word_is_not_locked() {
        let l = locked("<JA1ABC/1> K1ABC ???");
        let want: Vec<usize> = (0..58).chain(74..77).collect();
        assert_eq!(locked_range(&l), want);
        assert_eq!(l.values[..58], bits_of("<JA1ABC/1> K1ABC -15")[..58]);

        let l = locked("??? K1ABC RR73");
        assert_eq!(locked_range(&l), (29..77).collect::<Vec<_>>());
        assert_eq!(l.values[29..], bits_of("ZZ1ZZZ K1ABC RR73")[29..]);

        // `<MyCall> ??? ???` (iaptype 40): the first word and the type.
        let l = locked("<JA1ABC/1> ??? ???");
        assert_eq!(locked_range(&l), (0..29).chain(74..77).collect::<Vec<_>>());
    }

    /// Text that fixes nothing a receiver could rely on is refused, so a hint cannot silently
    /// lock nothing: free text, a `???` outside a three-word message, and a `???` in a message
    /// that does not pack as type 1 or 2 with the word filled in (a type 4 tail).
    #[test]
    fn text_that_locks_nothing_is_refused() {
        for text in [
            "HELLO WORLD",
            "??? K1ABC",
            "JA1ABC/1 <K1ABC> ???",
            "??? ??? ??? ???",
            "",
        ] {
            assert!(ApHint::new().with_message(text).is_err(), "{text:?}");
        }
    }

    /// `holds` is what the FT8 validator asks: every locked bit equal, the unknown ones free.
    #[test]
    fn holds_reads_only_the_locked_bits() {
        let l = locked("<JA1ABC/1> K1ABC ???");
        let mut sent = bits_of("<JA1ABC/1> K1ABC -07");
        assert!(l.holds(&sent));
        sent[63] ^= 1; // the report
        assert!(l.holds(&sent));
        sent[40] ^= 1; // the second call
        assert!(!l.holds(&sent));
    }

    /// `build_bits` of a per-pass hint is the message's own lock, and a hint that carries only
    /// messages is not "a call is known" (`has_info` is false: FT4, FST4 and Q65 read it).
    #[test]
    fn a_message_hint_builds_its_own_bits() {
        let base = ApHint::new().with_message("JA1ABC/1 <K1ABC> RR73").unwrap();
        assert!(!base.has_info());
        let (mask, _) = base.build_bits(174);
        assert!(
            mask.iter().all(|&m| m == 0),
            "the base hint locks nothing itself"
        );
        let pass = base.message_passes().next().unwrap();
        let (mask, values) = pass.build_bits(174);
        assert_eq!(mask.iter().filter(|&&m| m == 1).count(), 77);
        assert_eq!(values[..77], bits_of("JA1ABC/1 <K1ABC> RR73"));
    }

    /// FT4 and FST4 build their pass list in `wsjt_ap_list`, which does not read a hint's messages:
    /// the list is what it is for a hint without them, with or without the calls beside them.
    ///
    /// **Fails if** pass 13 reaches a protocol that has no gate and no guard for it.
    #[test]
    #[cfg(feature = "ft4")]
    fn ft4_does_not_read_messages() {
        use super::super::decode_request::wsjt_ap_list;
        let msg = ApHint::new().with_message("JA1ABC/1 <K1ABC> RR73").unwrap();
        assert_eq!(
            wsjt_ap_list::<crate::ft4::Ft4>(Some(&msg)),
            wsjt_ap_list::<crate::ft4::Ft4>(Some(&ApHint::new()))
        );
        let both = ApHint::new()
            .with_call1("K1ABC")
            .with_call2("W9XYZ")
            .with_message("JA1ABC/1 <K1ABC> RR73")
            .unwrap();
        let calls = ApHint::new().with_call1("K1ABC").with_call2("W9XYZ");
        assert_eq!(
            wsjt_ap_list::<crate::ft4::Ft4>(Some(&both)),
            wsjt_ap_list::<crate::ft4::Ft4>(Some(&calls))
        );
    }

    fn bits(text: &str) -> [u8; 77] {
        pack77_message(text, &Pack77Options::new()).unwrap().bits
    }

    /// A `/P` or `/R` on a call is the flag bit after its 28 bits and the message type (2 or 1), not
    /// part of the 28 bits: the lock is what `pack77` sends for the same text.
    ///
    /// **Fails if** the suffix is dropped (the flag 0, `pack28` of the whole text refusing it) or the
    /// type stays 001 for a `/P`.
    #[test]
    fn a_suffix_is_a_flag_and_the_message_type() {
        for (c1, c2, text, i3) in [
            ("JA1ABC/P", "K1ABC", "JA1ABC/P K1ABC -10", [0, 1, 0]),
            ("K1ABC", "JA1ABC/P", "K1ABC JA1ABC/P -10", [0, 1, 0]),
            ("JA1ABC/R", "K1ABC", "JA1ABC/R K1ABC -10", [0, 0, 1]),
            ("K1ABC", "W9XYZ", "K1ABC W9XYZ -10", [0, 0, 1]),
        ] {
            let (mask, values) = ApHint::new().with_call1(c1).with_call2(c2).build_bits(174);
            let want = bits(text);
            let locked: Vec<usize> = (0..77).filter(|&i| mask[i] == 1).collect();
            assert_eq!(locked, (0..58).chain(74..77).collect::<Vec<_>>(), "{text}");
            assert_eq!(values[..58], want[..58], "{text}");
            assert_eq!(values[74..77], i3, "{text}");
            assert_eq!(values[74..77], want[74..77], "{text}");
        }
        // One call alone: its 29 bits and the type.
        let (mask, values) = ApHint::new().with_call1("JA1ABC/P").build_bits(174);
        assert_eq!(mask.iter().filter(|&&m| m == 1).count(), 32);
        assert_eq!(values[..29], bits("JA1ABC/P K1ABC -10")[..29]);
        // `/R` on one call and `/P` on the other name no message: nothing is locked.
        let (mask, _) = ApHint::new()
            .with_call1("JA1ABC/R")
            .with_call2("K1ABC/P")
            .build_bits(174);
        assert!(mask.iter().all(|&m| m == 0));
    }

    /// `ApCall`: the 28 bits of the base call and the suffix, as `pack77` sends them; `message_type` the i3.
    ///
    /// **Fails if** `bits29` puts the flag elsewhere than after the 28 bits, or `/R` beside `/P` gets a type.
    #[test]
    fn an_ap_call_is_the_28_bits_and_the_flag() {
        let p = ApCall::parse("JA1ABC/P").unwrap();
        assert_eq!(p.n28(), pack28("JA1ABC").unwrap());
        assert_eq!(p.suffix(), ApSuffix::P);
        let sent = bits("JA1ABC/P K1ABC -10");
        for i in 0..29 {
            assert_eq!(((p.bits29() >> (28 - i)) & 1) as u8, sent[i], "bit {i}");
        }
        assert_eq!(ApCall::parse(" K1ABC ").unwrap().suffix(), ApSuffix::None);
        assert!(ApCall::parse("").is_none() && ApCall::parse("JA1ABC/1").is_none());
        let (r, p, s) = (
            ApCall::parse("W9XYZ/R"),
            ApCall::parse("K1ABC/P"),
            ApCall::parse("K1ABC"),
        );
        assert_eq!(ApCall::message_type(r, p), None);
        assert_eq!(ApCall::message_type(p, s), Some(2));
        assert_eq!(ApCall::message_type(r, s), Some(1));
        assert_eq!(ApCall::message_type(None, None), Some(1));
    }

    /// The fallible builders refuse what would lock nothing, and `has_info` is false for a hint whose calls
    /// lock nothing (#793 review: `skimmer --dx JA1ABC/1` ran passes 6 / 7 on the 3 type bits alone, band-wide).
    ///
    /// **Fails if** a call with no 28 bits (as a second call), a `/R` beside a `/P` or a numeric report is
    /// accepted, or such a hint still counts as information.
    #[test]
    fn a_hint_that_locks_nothing_is_refused_or_not_information() {
        assert!(
            ApHint::new().try_with_call1("JA1ABC/1").is_ok(),
            "hashable first call"
        );
        assert_eq!(
            ApHint::new().try_with_call2("JA1ABC/1").err(),
            Some(ApHintError::Call)
        );
        assert_eq!(
            ApHint::new().try_with_call1("").err(),
            Some(ApHintError::Call)
        );
        assert_eq!(
            ApHint::new()
                .try_with_call1("JA1ABC/R")
                .unwrap()
                .try_with_call2("K1ABC/P")
                .err(),
            Some(ApHintError::Suffixes)
        );
        assert_eq!(
            ApHint::new()
                .try_with_call2("K1ABC/P")
                .unwrap()
                .try_with_call1("JA1ABC/R")
                .err(),
            Some(ApHintError::Suffixes)
        );
        assert!(ApHint::new().try_with_report("RR73").is_ok());
        assert_eq!(
            ApHint::new().try_with_report("-10").err(),
            Some(ApHintError::Report)
        );

        // the infallible builders still take them; `has_info` says the hint locks nothing
        assert!(!ApHint::new().with_call2("JA1ABC/1").has_info());
        let mixed = ApHint::new().with_call1("JA1ABC/R").with_call2("K1ABC/P");
        assert!(!mixed.has_info());
        assert!(mixed.build_bits(174).0.iter().all(|&m| m == 0));
        assert!(
            !ApHint::new()
                .with_call1("JA1ABC/R")
                .with_call2("K1ABC/P")
                .with_report("RRR")
                .has_info()
        );
        // and for what does lock
        assert!(ApHint::new().with_call2("K1ABC").has_info());
        assert!(
            ApHint::new()
                .with_call1("JA1ABC/1")
                .with_call2("K1ABC")
                .has_info()
        );
        assert!(
            ApHint::new()
                .with_call1("CQ")
                .with_call2("JL1NIE")
                .has_info()
        );
        // a call that does not lock contributes no type bits either
        let (mask, _) = ApHint::new().with_call2("JA1ABC/1").build_bits(174);
        assert!(mask.iter().all(|&m| m == 0));
    }

    /// `lockable_call` and `first_call_usable`: what the QSO context hands to the hint.
    #[test]
    fn which_calls_a_hint_can_use() {
        for (call, lockable, usable) in [
            ("JA1ABC", true, true),
            ("JA1ABC/P", true, true),
            ("JA1ABC/R", true, true),
            ("CQ", true, true),
            ("JA1ABC/1", false, true),
            ("PJ4/K1ABC", false, true),
            ("K1ABC/P/R", false, true), // two suffixes: not a base call, but a hashable one
            ("", false, false),
            ("X", false, false),
        ] {
            assert_eq!(lockable_call(call), lockable, "{call:?} lockable");
            assert_eq!(ApHint::first_call_usable(call), usable, "{call:?} usable");
        }
    }

    /// A first call that is a hash: the messages a station with such a call is sent, under the
    /// pass ids of the lockable forms, each the bits `pack77` gives the text, and a form the
    /// `allow` mask refuses left out (`ft8apsetvar.f90`: `apsymmyns1`, `apsymmyns2`, `apsymmynsrrr` / `rr73` /
    /// `73`).
    ///
    /// **Fails if** the type 1 / type 4 split is wrong (a report is a type 1 message, RRR / RR73 / 73 a
    /// type 4 one), or a pass is built from a call it cannot lock.
    #[test]
    fn a_hashed_first_call_gets_the_messages_it_is_sent() {
        let hint = ApHint::new().with_call1("JA1ABC/1").with_call2("K1ABC");
        let passes = crate::msg::pipeline_ap::ap_passes(&hint);
        let ids: Vec<u8> = passes.iter().map(|p| p.1).collect();
        assert_eq!(ids, [9, 10, 11, 8, 5]);
        for (h, id) in &passes {
            let (mask, values) = h.build_bits(174);
            let (text, lock): (&str, Vec<usize>) = match id {
                5 => ("<JA1ABC/1> K1ABC -15", (0..29).chain(74..77).collect()),
                8 => ("<JA1ABC/1> K1ABC -15", (0..58).chain(74..77).collect()),
                9 => ("JA1ABC/1 <K1ABC> RRR", (0..77).collect()),
                10 => ("JA1ABC/1 <K1ABC> RR73", (0..77).collect()),
                _ => ("JA1ABC/1 <K1ABC> 73", (0..77).collect()),
            };
            let locked: Vec<usize> = (0..77).filter(|&i| mask[i] == 1).collect();
            assert_eq!(locked, lock, "pass {id}");
            let want = bits(text);
            assert!(
                locked.iter().all(|&i| values[i] == want[i]),
                "pass {id}: {text}"
            );
        }
        let only8 = hint.clone().with_allow(ApPassMask::only(&[8]));
        assert_eq!(
            crate::msg::pipeline_ap::ap_passes(&only8)
                .iter()
                .map(|p| p.1)
                .collect::<Vec<_>>(),
            [8]
        );
        // The first call alone: pass 5 only. Two calls with no 28 bits: no message to lock.
        let one = ApHint::new().with_call1("JA1ABC/1");
        assert_eq!(
            crate::msg::pipeline_ap::ap_passes(&one)
                .iter()
                .map(|p| p.1)
                .collect::<Vec<_>>(),
            [5]
        );
        assert!(one.first_call_pass().is_none());
        let both = ApHint::new().with_call1("JA1ABC/1").with_call2("PJ4/K1ABC");
        assert!(both.hashed_passes().is_none());
    }
}
