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

use super::wsjt77::{has_rp_suffix, pack_grid4, pack28};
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
/// 9 / 10 / 11 both calls and `RRR` / `RR73` / `73`, 12 the blind `CQ`).
/// Pass 13, `RR73` in its other code ([`ApHint::grid_rr73`]), runs where pass 10 may.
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
/// boards' fixed-size QSO context (`ft8::decode_block::ApContext`) holds it without allocating. A call with no 28 bits (`/1`, compound, `<hashed>`) is not one.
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
    /// Known first callsign (e.g. "CQ", "JA1ABC"). Locks message bits 0–28.
    pub call1: Option<String>,
    /// Known second callsign (e.g. "3Y0Z"). Locks message bits 29–57.
    pub call2: Option<String>,
    /// Known grid locator (e.g. "PM95"). Locks bits 58–73.
    pub grid: Option<String>,
    /// Known response token: "RRR", "RR73", or "73". Locks bits 58–73.
    pub report: Option<String>,
    /// Also try the pair's `RR73` as WSJT-X up to 3.2 sends it, the grid square RR73
    /// (32373), wherever pass 10 tries the acknowledgment `MAXGRID4 + 3` (32403): pass 13,
    /// right after pass 10. It is what `iaptype` 6 locks in rc1 (`mrr73`, `ft8b.f90:47` and
    /// `fst4_decode.f90:79`; in `ft4_decode.f90:163-166` a packed `MyCall HisCall RR73`),
    /// and what the stations that run that code send. Default: off.
    ///
    /// **A divergence from WSJT-X**: each version locks one code, its own (rc1 the grid,
    /// v3.3.0-beta3 on the acknowledgment); with this a decode tries both.
    pub grid_rr73: bool,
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
    /// Set [`grid_rr73`](Self::grid_rr73).
    pub fn with_grid_rr73(mut self, on: bool) -> Self {
        self.grid_rr73 = on;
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

    /// True if any AP field is populated.
    pub fn has_info(&self) -> bool {
        self.call1.is_some() || self.call2.is_some()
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

        // Write 28-bit packed call + 1-bit flag (=0) starting at `start`.
        let mut set_call_bits = |call: &str, start: usize| {
            if let Some(n28) = pack28(call) {
                for i in 0..28 {
                    let bit = ((n28 >> (27 - i)) & 1) as u8;
                    mask[start + i] = 1;
                    values[start + i] = bit;
                }
                // Flag bit (ipa/ipb) = 0 for standard calls.
                mask[start + 28] = 1;
                values[start + 28] = 0;
            }
        };

        if let Some(ref c1) = self.call1 {
            set_call_bits(c1, 0);
        }
        if let Some(ref c2) = self.call2 {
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

        // Lock message type i3 = 001 (Type 1 standard) when any call known.
        if self.has_info() {
            mask[74] = 1;
            values[74] = 0;
            mask[75] = 1;
            values[75] = 0;
            mask[76] = 1;
            values[76] = 1;
        }

        (mask, values)
    }

    /// Number of AP-locked message bits (informational; callers use it to
    /// scale per-pass confidence thresholds).
    pub fn locked_bits(&self, n_codeword: usize) -> usize {
        let (mask, _) = self.build_bits(n_codeword);
        mask.iter().filter(|&&m| m != 0).count()
    }
}
