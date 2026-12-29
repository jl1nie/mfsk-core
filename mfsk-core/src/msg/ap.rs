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

use super::hash_table::CallsignHashTable;
use super::wsjt77::{
    NTOKENS, Pack77Options, has_rp_suffix, pack_grid4, pack28, pack28_hash, pack77_message,
    unpack77_with_hash,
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

/// What one call of an [`ApHint`] locks.
///
/// `CALL/P` is type 2 (`i3 = 2`) with the flag after the call set, `CALL/R` type 1 with the flag
/// (`packjt77.f90`), `<CALL>` the call's 22-bit hash in a type 1 message: what a standard station
/// sends when it replies to a non-standard call.
///
/// **A divergence from WSJT-X's standard decoder** for `/P`: `ft8apset.f90` gives the AP up for a
/// message that is not `i3 = 1`. The multithreaded decoder (`lib/ft8var/ft8apsetvar.f90`) locks
/// `i3 = 2`. **FT8 only**: FT4, FST4 and Q65 keep the `i3 = 1` rule ([`ApHint::i3_1_calls_only`]).
/// Measurement: `docs/notes/APHINT_SLASH_HASH.md`.
#[derive(Clone, Copy, Debug)]
enum Lock {
    Call(ApCall),
    /// The 28 bits of `<CALL>`.
    Hash(u32),
}

impl Lock {
    fn parse(call: &str) -> Option<Self> {
        // Any case, as `pack28` takes it (`split_suffix` looks for an upper-case `/P`, `/R`).
        let call = call.trim().to_ascii_uppercase();
        if call.starts_with('<') {
            pack28_hash(&call).map(Lock::Hash)
        } else {
            ApCall::parse(&call).map(Lock::Call)
        }
    }

    /// The 29 bits of the slot, in message order from bit 28 down.
    fn bits29(self) -> u32 {
        match self {
            Lock::Call(c) => c.bits29(),
            Lock::Hash(n28) => n28 << 1,
        }
    }

    fn suffix(self) -> ApSuffix {
        match self {
            Lock::Call(c) => c.suffix(),
            Lock::Hash(_) => ApSuffix::None,
        }
    }
}

/// Whether a type 1 / 2 message can hold `a` then `b` (`packjt77` refuses the others): no hash
/// beside a suffixed call, no hash after `CQ` / `DE` / `QRZ`, no `/R` beside `/P`.
fn pair_packs(a: Lock, b: Lock) -> bool {
    let suffixed = |l: Lock| l.suffix() != ApSuffix::None;
    match (a, b) {
        (Lock::Call(x), Lock::Call(y)) => ApCall::message_type(Some(x), Some(y)).is_some(),
        (Lock::Hash(_), _) => !suffixed(b),
        (Lock::Call(x), Lock::Hash(_)) => !suffixed(a) && x.n28() >= NTOKENS,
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
    /// The 29 bits of `call1` / `call2` when they are not what `pack28` gives: a hashed `<MyCall>` or a `/R` call,
    /// as [`ap_calls`] packs them. `None` for every call a caller sets, which keeps the `pack28` lock.
    pub(crate) packed: [Option<u32>; 2],
}

// Which of these a build reaches depends on its protocol and FFT features.
#[allow(dead_code)]
/// Which message upstream packs to get the a-priori symbols of the two calls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ApSet {
    /// `ft8apset.f90` (FT8, Q65): `MyCall HisCall RRR`, a nonstandard MyCall as `<MyCall>`, dummy `KA1ABC`.
    Ft8apset,
    /// `ft4_decode.f90` / `fst4_decode.f90`: `MyCall HisCall RR73` as typed, MyCall as the dummy.
    Ft4Fst4,
}

// Which of these a build reaches depends on its protocol and FFT features.
#[allow(dead_code)]
/// The 29 message bits of MyCall and, with a DxCall, of it too, or `None` where upstream runs no `iaptype` 2 and up:
/// no MyCall, or the message is not a type 1 one that reads back as written (a compound DxCall, `/P`, and for FT4 / FST4
/// a nonstandard MyCall).
pub(crate) fn ap_calls(my: &str, his: &str, set: ApSet) -> Option<(u32, Option<u32>)> {
    let (my, his) = (
        my.trim().to_ascii_uppercase(),
        his.trim().to_ascii_uppercase(),
    );
    if my.len() < 3 {
        return None;
    }
    let dummy = his.len() < 3;
    let other = match set {
        _ if !dummy => his.clone(),
        ApSet::Ft8apset => "KA1ABC".to_string(),
        ApSet::Ft4Fst4 => my.clone(),
    };
    let message = match set {
        ApSet::Ft8apset if !stdcall(&my) => alloc::format!("<{my}> {other} RRR"),
        ApSet::Ft8apset => alloc::format!("{my} {other} RRR"),
        ApSet::Ft4Fst4 => alloc::format!("{my} {other} RR73"),
    };
    let packed = pack77_message(&message, &Pack77Options::new()).ok()?;
    let mut table = CallsignHashTable::new();
    table.insert(&my);
    table.insert(&other);
    if packed.i3 != 1 || unpack77_with_hash(&packed.bits, &table).as_deref() != Some(&message) {
        return None;
    }
    let slot = |start: usize| {
        packed.bits[start..start + 29]
            .iter()
            .fold(0u32, |v, &b| v << 1 | u32::from(b))
    };
    Some((slot(0), (!dummy).then(|| slot(29))))
}

// Which of these a build reaches depends on its protocol and FFT features.
#[allow(dead_code)]
/// `stdcall` (`lib/qra/q65/q65_set_list.f90`), the test `ft8apset` brackets a MyCall by: the right-most digit is the
/// second or third character, a letter stands before it, not all of what stands before it is digits, and at most three
/// letters follow. It does not look at a slash.
fn stdcall(call: &str) -> bool {
    let w = call.as_bytes();
    let Some(area) = w.iter().rposition(u8::is_ascii_digit) else {
        return false;
    };
    let (head, tail) = (&w[..area], &w[area + 1..]);
    (1..=2).contains(&area)
        && head.iter().any(u8::is_ascii_alphabetic)
        && head.iter().filter(|c| c.is_ascii_digit()).count() < area
        && tail.iter().filter(|c| c.is_ascii_alphabetic()).count() <= 3
}

impl ApHint {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn with_call1(mut self, call: &str) -> Self {
        self.call1 = Some(call.to_string());
        self.packed[0] = None;
        self
    }
    pub fn with_call2(mut self, call: &str) -> Self {
        self.call2 = Some(call.to_string());
        self.packed[1] = None;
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

    // Which of these a build reaches depends on its protocol and FFT features.
    #[allow(dead_code)]
    /// Lock `call` in slot `slot` (0 or 1) with the 29 bits [`ap_calls`] gave for it. A call `pack28` packs keeps that
    /// path.
    pub(crate) fn with_packed_call(mut self, slot: usize, call: &str, bits29: u32) -> Self {
        self = if slot == 0 {
            self.with_call1(call)
        } else {
            self.with_call2(call)
        };
        if pack28(call).is_none() {
            self.packed[slot] = Some(bits29);
        }
        self
    }

    // Which of these a build reaches depends on its protocol and FFT features.
    #[allow(dead_code)]
    /// `iaptype` 2 of this hint: its first call alone.
    pub(crate) fn first_call_only(&self) -> Option<ApHint> {
        let mut h = ApHint::new().with_call1(self.call1.as_deref()?);
        h.packed[0] = self.packed[0];
        Some(h)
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

        // Each call's 28 bits and its flag. A call with no such form (`/1`, compound, `<...>`)
        // locks nothing, and two calls that no message carries lock neither.
        let lock = |slot: usize, call: &Option<String>| -> Option<(u32, ApSuffix)> {
            let call = call.as_deref()?;
            match self.packed[slot] {
                Some(bits29) => Some((bits29, ApSuffix::None)),
                None => Lock::parse(call).map(|l| (l.bits29(), l.suffix())),
            }
        };
        let pair_ok = match (
            self.call1.as_deref().and_then(Lock::parse),
            self.call2.as_deref().and_then(Lock::parse),
        ) {
            (Some(a), Some(b)) if self.packed == [None, None] => pair_packs(a, b),
            _ => true,
        };
        let (mut any_locked, mut type2) = (false, false);
        if pair_ok {
            for (slot, call) in [&self.call1, &self.call2].into_iter().enumerate() {
                let Some((bits29, suffix)) = lock(slot, call) else {
                    continue;
                };
                for i in 0..29 {
                    mask[29 * slot + i] = 1;
                    values[29 * slot + i] = (bits29 >> (28 - i)) as u8 & 1;
                }
                any_locked = true;
                type2 |= suffix == ApSuffix::P;
            }
        }

        // A hint that names calls and can lock none of them locks nothing: a report alone would be
        // tried on every candidate, against no call.
        if !any_locked && self.has_info() {
            return (mask, values);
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

        // The message type, when a call is locked: i3 = 001, or 010 with a `/P`.
        if any_locked {
            mask[74..77].fill(1);
            values[74..77].copy_from_slice(&[0, u8::from(type2), u8::from(!type2)]);
        }

        (mask, values)
    }

    /// Whether a decoded message still has this hint's hashed calls in the fields they were locked
    /// into. A hash reads `<...>` without a table, so the callsign test cannot check it, and a
    /// clamped LLR is not a hard constraint. Not an independent test of the call.
    // Used by FT8's AP validator, which is host-only (`fft-rustfft`).
    #[cfg_attr(not(feature = "fft-rustfft"), allow(dead_code))]
    pub(crate) fn hashed_calls_hold(&self, msg77: &[u8]) -> bool {
        [&self.call1, &self.call2]
            .into_iter()
            .enumerate()
            .all(|(slot, call)| match call.as_deref().and_then(Lock::parse) {
                Some(Lock::Hash(n28)) => {
                    (0..28).all(|i| msg77[29 * slot + i] == (n28 >> (27 - i)) as u8 & 1)
                }
                _ => true,
            })
    }

    /// The hint with only the calls a type 1 message holds: what FT4, FST4 and Q65 lock from a
    /// caller's hint (`ft4_decode.f90`, `fst4_decode.f90`, `q65_decode.f90`'s `ft8apset`: no
    /// `i3 = 1`, no AP). A hint left with no call keeps no grid and no report either.
    // Used by `ap_bits_for` (FT4, FST4) and Q65's mask.
    #[cfg_attr(
        not(any(feature = "ft4", feature = "fst4", feature = "q65")),
        allow(dead_code)
    )]
    pub(crate) fn i3_1_calls_only(&self) -> ApHint {
        let keep = |c: &Option<String>| {
            c.clone().filter(
                |c| matches!(Lock::parse(c), Some(l @ Lock::Call(_)) if l.suffix() != ApSuffix::P),
            )
        };
        let mut h = self.clone();
        // A packed slot (`ap_calls`: a `<MyCall>`, a `/R`) is upstream's own, not a caller's text.
        if h.packed[0].is_none() {
            h.call1 = keep(&self.call1);
        }
        if h.packed[1].is_none() {
            h.call2 = keep(&self.call2);
        }
        if self.has_info() && !h.has_info() {
            (h.grid, h.report) = (None, None);
        }
        h
    }

    /// Number of AP-locked message bits (informational; callers use it to
    /// scale per-pass confidence thresholds).
    pub fn locked_bits(&self, n_codeword: usize) -> usize {
        let (mask, _) = self.build_bits(n_codeword);
        mask.iter().filter(|&&m| m != 0).count()
    }
}

#[cfg(test)]
mod apset_tests {
    use super::*;

    /// The 29 bits a slot of `message` holds.
    fn slot(message: &str, start: usize) -> u32 {
        let bits = pack77_message(message, &Pack77Options::new()).unwrap().bits;
        bits[start..start + 29]
            .iter()
            .fold(0u32, |v, &b| v << 1 | u32::from(b))
    }

    #[test]
    fn ft8apset_brackets_a_nonstandard_mycall() {
        let got = ap_calls("PJ4/K1ABC", "W9XYZ", ApSet::Ft8apset).unwrap();
        let sent = "<PJ4/K1ABC> W9XYZ -15";
        assert_eq!(got, (slot(sent, 0), Some(slot(sent, 29))));
        // No DxCall: the dummy `KA1ABC` gives MyCall's bits alone.
        assert_eq!(
            ap_calls("PJ4/K1ABC", "", ApSet::Ft8apset),
            Some((got.0, None))
        );
    }

    #[test]
    fn a_suffix_r_packs_in_type_1_and_p_does_not() {
        let got = ap_calls("K1ABC", "W9XYZ/R", ApSet::Ft8apset).unwrap();
        assert_eq!(got.1.unwrap() & 1, 1, "the /R flag bit");
        for set in [ApSet::Ft8apset, ApSet::Ft4Fst4] {
            assert!(ap_calls("K1ABC", "W9XYZ/R", set).is_some(), "{set:?}");
            assert_eq!(ap_calls("K1ABC", "W9XYZ/P", set), None, "{set:?}");
            assert_eq!(ap_calls("K1ABC", "PJ4/W9XYZ", set), None, "{set:?}");
            assert_eq!(ap_calls("", "W9XYZ", set), None, "{set:?}");
        }
    }

    #[test]
    fn ft4_and_fst4_do_not_hash_a_mycall() {
        assert_eq!(ap_calls("PJ4/K1ABC", "W9XYZ", ApSet::Ft4Fst4), None);
        let standard = ap_calls("K1ABC", "", ApSet::Ft4Fst4).unwrap();
        assert_eq!(standard, (slot("K1ABC W9XYZ -15", 0), None));
    }

    /// The packed bits are what a lock is built from; a standard call keeps the `pack28` path.
    #[test]
    fn a_packed_call_locks_the_message_that_is_sent() {
        let (my, his) = ap_calls("PJ4/K1ABC", "W9XYZ", ApSet::Ft8apset).unwrap();
        let hint = ApHint::new()
            .with_packed_call(0, "PJ4/K1ABC", my)
            .with_packed_call(1, "W9XYZ", his.unwrap());
        assert!(hint.packed[0].is_some() && hint.packed[1].is_none());
        let (mask, values) = hint.build_bits(77);
        let sent = pack77_message("<PJ4/K1ABC> W9XYZ -15", &Pack77Options::new())
            .unwrap()
            .bits;
        for i in 0..58 {
            assert_eq!((mask[i], values[i]), (1, sent[i]), "bit {i}");
        }
        // A caller's own `with_call1` drops the packed bits.
        assert!(hint.with_call1("K1ABC").packed[0].is_none());
    }
}

#[cfg(test)]
mod slash_hash_tests {
    use super::*;

    #[test]
    fn a_call_is_locked_in_any_case() {
        for call in ["JA1ABC/P", "JA1ABC/R", "<JA1ABC/1>"] {
            let bits = |c: &str| ApHint::new().with_call1(c).build_bits(77);
            assert_eq!(bits(&call.to_ascii_lowercase()), bits(call), "{call}");
            assert!(bits(call).0.contains(&1), "{call}");
        }
    }

    /// Calls given and none lockable: no report either, here and for FT4 / FST4 / Q65.
    #[test]
    fn a_hint_whose_calls_lock_nothing_locks_no_report() {
        let hint = |a: &str, b: &str| {
            ApHint::new()
                .with_call1(a)
                .with_call2(b)
                .with_report("RR73")
        };
        for (a, b) in [("JA1ABC/1", "PJ4/K1ABC"), ("JA1ABC/R", "K1XYZ/P")] {
            assert_eq!(hint(a, b).locked_bits(77), 0, "{a} {b}");
        }
        assert_eq!(
            hint("JA1ABC/P", "K1XYZ/P")
                .i3_1_calls_only()
                .locked_bits(77),
            0
        );
        // One type 1 call left: it and the report are locked.
        assert_eq!(
            hint("JA1ABC/P", "K1XYZ").i3_1_calls_only().locked_bits(77),
            48
        );
    }
}
