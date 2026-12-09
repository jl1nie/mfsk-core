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

use super::wsjt77::{NTOKENS, pack_grid4, pack28, pack28_hash};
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

/// How one callsign of a hint is locked into a Type 1 / Type 2 message: the 28-bit field, the
/// `/R` / `/P` flag after it, and whether the message is Type 2.
///
/// `CALL/P` is Type 2 (`i3 = 2`) with the flag set and `CALL/R` Type 1 with the flag set, as
/// `pack77` writes them (`packjt77.f90:2688-2697`); `<CALL>` is the call's 22-bit hash
/// (`NTOKENS + hash22`), what a standard station sends for a non-standard call it is replying to.
///
/// **Against WSJT-X, per protocol.** FT8 / Q65 (`ft8apset.f90:44-57`, v3.3.0-beta13): a `/R` call
/// and a hashed non-standard MyCall (`<MyCall> HisCall RRR`) pack as `i3 = 1` and are locked, as
/// here; a `/P` call packs as `i3 = 2` and `ft8b` gives the whole AP up. **That is the divergence**:
/// the opt-in multithreaded decoder (`lib/ft8var/ft8apsetvar.f90`, `730110112`, `dee5ef90e`, first
/// in v3.3.0-beta13) accepts `i3 = 2`, and this follows it. FT4 / FST4 (`ft4_decode.f90:179-184`,
/// `fst4_decode.f90:379-384`) pack `MyCall HisCall RR73` with no brackets and give up unless
/// `i3 = 1`: `ap_bits_for` keeps that (see [`ApHint::i3_1_calls_only`]).
/// Measurement: `docs/notes/APHINT_SLASH_HASH.md`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct LockedCall {
    pub n28: u32,
    pub flag: bool,
    pub type2: bool,
    pub hashed: bool,
    /// `CQ`, `DE`, `QRZ`, `CQ_xxxx`: a token, not a call.
    pub token: bool,
}

/// Whether two locks can be the two calls of one message `pack77` writes
/// (`packjt77_grammar.f90:905-918`): a hash does not stand beside a suffixed call, a `CQ` is not
/// followed by a hash, and `/R` and `/P` are not mixed.
pub(crate) fn pair_packs(a: &LockedCall, b: &LockedCall) -> bool {
    if (a.hashed && b.flag) || (b.hashed && a.flag) || (a.token && b.hashed) {
        return false;
    }
    !(a.flag && b.flag && a.type2 != b.type2)
}

/// The lock for `call`; `None` when it has no 28-bit form (a non-standard call, a malformed hash).
pub(crate) fn lock_call(call: &str) -> Option<LockedCall> {
    let c = call.trim().to_ascii_uppercase();
    if c.starts_with('<') {
        return pack28_hash(&c).map(|n28| LockedCall {
            n28,
            flag: false,
            type2: false,
            hashed: true,
            token: false,
        });
    }
    let (base, flag, type2) = if let Some(b) = c.strip_suffix("/P") {
        (b, true, true)
    } else if let Some(b) = c.strip_suffix("/R") {
        (b, true, false)
    } else {
        (c.as_str(), false, false)
    };
    pack28(base).map(|n28| LockedCall {
        n28,
        flag,
        type2,
        hashed: false,
        token: n28 < NTOKENS,
    })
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

        // Write the 28-bit field of a call and its /R-/P flag at `start`; the call that has
        // no 28-bit form locks nothing (and no longer locks the message type for it).
        let mut any_locked = false;
        let mut type2 = false;
        // Two calls that no message carries (`pair_packs`) lock neither: such a hypothesis could
        // only waste a pass or produce a phantom.
        let pair_ok = match (
            self.call1.as_deref().and_then(lock_call),
            self.call2.as_deref().and_then(lock_call),
        ) {
            (Some(a), Some(b)) => pair_packs(&a, &b),
            _ => true,
        };
        let mut set_call_bits = |call: &str, start: usize| {
            if let Some(l) = lock_call(call) {
                for i in 0..28 {
                    let bit = ((l.n28 >> (27 - i)) & 1) as u8;
                    mask[start + i] = 1;
                    values[start + i] = bit;
                }
                mask[start + 28] = 1;
                values[start + 28] = l.flag as u8;
                any_locked = true;
                type2 |= l.type2;
            }
        };

        if pair_ok {
            if let Some(ref c1) = self.call1 {
                set_call_bits(c1, 0);
            }
            if let Some(ref c2) = self.call2 {
                set_call_bits(c2, 29);
            }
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

        // Lock the message type when a call is locked: i3 = 001 (Type 1), or 010 (Type 2) when
        // a call carries `/P`.
        if any_locked {
            mask[74] = 1;
            values[74] = 0;
            mask[75] = 1;
            values[75] = type2 as u8;
            mask[76] = 1;
            values[76] = !type2 as u8;
        }

        (mask, values)
    }

    /// Whether a decoded message still has the hashed calls of this hint in the fields they were
    /// locked into. The text of a hash is `<...>` without a table, so the callsign test cannot
    /// check it. This is a consistency check of the decoded codeword with the lock (a clamped
    /// LLR is not a hard constraint), not an independent test of the call: the hash is 22 bits.
    // Used by FT8's AP validator, which is host-only (`fft-rustfft`).
    #[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))]
    pub(crate) fn hashed_calls_hold(&self, msg77: &[u8]) -> bool {
        let holds = |call: &Option<String>, start: usize| match call.as_deref().and_then(lock_call)
        {
            Some(l) if l.hashed => {
                (0..28).all(|i| msg77[start + i] == ((l.n28 >> (27 - i)) & 1) as u8)
            }
            _ => true,
        };
        holds(&self.call1, 0) && holds(&self.call2, 29)
    }

    /// The hint with the calls that only a Type 2 / hash message carries left out: what FT4 and
    /// FST4 lock (`ft4_decode.f90:179-184`, `fst4_decode.f90:379-384`: no `i3 = 1`, no AP).
    // Used by `ap_bits_for`: FT4 and FST4.
    #[cfg_attr(not(any(feature = "ft4", feature = "fst4")), allow(dead_code))]
    pub(crate) fn i3_1_calls_only(&self) -> ApHint {
        let keep = |c: &Option<String>| {
            c.as_deref()
                .filter(|c| lock_call(c).is_none_or(|l| !l.hashed && !l.type2))
                .map(String::from)
        };
        let mut h = self.clone();
        h.call1 = keep(&self.call1);
        h.call2 = keep(&self.call2);
        h
    }

    /// Number of AP-locked message bits (informational; callers use it to
    /// scale per-pass confidence thresholds).
    pub fn locked_bits(&self, n_codeword: usize) -> usize {
        let (mask, _) = self.build_bits(n_codeword);
        mask.iter().filter(|&&m| m != 0).count()
    }
}
