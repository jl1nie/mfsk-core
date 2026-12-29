// SPDX-License-Identifier: GPL-3.0-only
//! Q65 message codec.
//!
//! Q65 reuses the same 77-bit WSJT message format as FT8 / FT4 / FST4
//! (`super::wsjt77`). The only Q65-specific detail at the message
//! layer is the bit-to-GF(64)-symbol packing that feeds the QRA
//! encoder: 77 bits go in as **13 GF(64) symbols** with layout `12 ×
//! 6 bits + 1 × 5 bits`, with the last symbol's LSB — a spare bit,
//! 0 except in WSJT-X 3.2's Q65 Pileup mode — completing a 6-bit
//! symbol value.
//!
//! Mirrors the Fortran code in `lib/qra/q65/genq65.f90`:
//!
//! ```text
//! read(c77, '(12b6.6, b5.5)') dgen   ! pack 77 bits into 13 ints (last is 5-bit)
//! dgen(13) = 2 * dgen(13) + iflag    ! left-shift the 13th symbol; iflag is the spare 78th bit
//! ```
//!
//! [`Q65Message`] is the [`MessageCodec`] surface; it delegates pack /
//! unpack to the existing 77-bit wsjt77 helpers and just records the
//! correct `CRC_BITS = 12` for Q65 (the CRC-12 lives at the FEC
//! layer; see [`crate::fec::qra::Q65Codec`]).

use alloc::string::String;
use alloc::vec::Vec;

use super::ap::ApHint;
use super::wsjt77;
use super::{CallsignHashTable, Wsjt77Message};
use crate::engine::{DecodeContext, MessageCodec, MessageFields};

/// The 15-bit field `genq65.f90` rewrites: `c77(60:74)`, 0-based `59..74`.
const RPT15: core::ops::Range<usize> = 59..74;
/// `RR73` as a grid square (32373) — what `pack77` produced up to WSJT-X 3.2 and what
/// `genq65.f90` still rewrites.
const GRID_RR73: u32 = 32373;
/// `RR73` as the explicit acknowledgement, `MAXGRID4 + 3`.
const EXPLICIT_RR73: u32 = 32403;

/// Rewrite a grid-square `RR73` into the explicit `RR73` acknowledgement,
/// as `genq65.f90` does before encoding:
///
/// ```text
/// read(c77(60:74),'(b15)') ng15
/// if(ng15.eq.32373) c77(60:74)='111111010010011'    !Message is RR73
/// ```
///
/// [`wsjt77::pack77`] has packed `RR73` as the acknowledgment since v3.3.0-beta3
/// (58c7a522f), so for our own packs this is a no-op; upstream keeps the rewrite in
/// beta4 (`genq65.f90:43`) and so do we. Up to 3.2 `pack77` sent the grid and only
/// Q65 rewrote it.
/// Like upstream, the field is read whatever the message type.
pub fn q65_rr73_fixup(bits77: &mut [u8; 77]) {
    let ng15 = bits77[RPT15]
        .iter()
        .fold(0u32, |a, &b| (a << 1) | (b & 1) as u32);
    if ng15 == GRID_RR73 {
        for (i, bit) in bits77[RPT15].iter_mut().enumerate() {
            *bit = ((EXPLICIT_RR73 >> (14 - i)) & 1) as u8;
        }
    }
}

/// [`wsjt77::pack77`] followed by [`q65_rr73_fixup`]: the 77 bits `genq65.f90`
/// encodes for a standard message.
pub fn pack77_q65(call1: &str, call2: &str, grid_or_report: &str) -> Option<[u8; 77]> {
    let mut bits = wsjt77::pack77(call1, call2, grid_or_report)?;
    q65_rr73_fixup(&mut bits);
    Some(bits)
}

/// What `genq65.f90` makes of the message `"<call1> <call2> <tail>"` — the shape of every
/// message in Q65's full-AP list (`q65_set_list2`): `pack77_legacy_truncating_fallback`, then
/// the `RR73` rewrite of [`q65_rr73_fixup`].
///
/// - a standard message (types 1 and 2) packs as [`pack77_q65`] does;
/// - otherwise the normalised message (upper case, blanks collapsed) is free text, **cut to its
///   first 13 characters** when longer (`pack77_legacy_truncating_result`), if those characters
///   are all in the free-text alphabet;
/// - otherwise `None`: `genq65`'s `*** bad message ***`, whose `itone` is 0 and whose list
///   codewords are all -1.
///
/// Only the families a bare `call call tail` message can reach are tried. Types 0.1, 0.3-0.6,
/// 3, 4 and 5 need a `;`, a field-day or contest exchange, or `<hashed>` calls, none of which
/// the list's tails (`grid`, `R grid`, `RRR`, `RR73`, `73`) carry.
pub fn pack77_q65_list_message(call1: &str, call2: &str, tail: &str) -> Option<[u8; 77]> {
    if let Some(bits) = pack77_q65(call1, call2, tail) {
        return Some(bits);
    }
    // `pack77_normalized_message`: upper case, runs of blanks collapsed, 37 characters at most.
    let mut msg = String::new();
    let mut prev_blank = true;
    for c in [call1, " ", call2, " ", tail].concat().chars().take(37) {
        let c = if c == '\0' {
            ' '
        } else {
            c.to_ascii_uppercase()
        };
        if c == ' ' && prev_blank {
            continue;
        }
        msg.push(c);
        prev_blank = c == ' ';
    }
    let msg = msg.trim_end();
    if msg.is_empty() {
        return None;
    }
    let payload: String = msg.chars().take(13).collect();
    let mut bits = wsjt77::pack77_free_text(&payload)?;
    q65_rr73_fixup(&mut bits);
    Some(bits)
}

/// Pack a 77-bit WSJT message (LSB / MSB convention matching
/// [`super::wsjt77`]: each byte holds one bit in its LSB) into the
/// 13-GF(64)-symbol vector that feeds Q65's QRA encoder.
///
/// Layout: `symbols[0..12]` carry bits `0..72` six at a time
/// (MSB-first within each symbol). `symbols[12]` carries bits
/// `72..77` in its top five bits, with the LSB zero-padded to make
/// it a valid 6-bit GF(64) value.
pub fn pack77_to_symbols(bits77: &[u8; 77]) -> [i32; 13] {
    pack77_to_symbols_flagged(bits77, false)
}

/// [`pack77_to_symbols`] with the spare 78th bit set to `copied_last_tx`:
/// `genq65.f90`'s `dgen(13)=2*dgen(13)+iflag`. WSJT-X 3.2 sets it in Q65
/// Pileup mode when the station being answered is the one whose last
/// transmission was copied (`mainwindow.cpp:7673-7679`).
pub fn pack77_to_symbols_flagged(bits77: &[u8; 77], copied_last_tx: bool) -> [i32; 13] {
    let mut out = [0_i32; 13];
    for (i, slot) in out.iter_mut().enumerate().take(12) {
        let mut s = 0_i32;
        for b in 0..6 {
            s = (s << 1) | (bits77[6 * i + b] & 1) as i32;
        }
        *slot = s;
    }
    // Last symbol: 5 bits from bits77[72..77], shift left by 1 to
    // zero-pad the LSB into a 6-bit symbol value.
    let mut last = 0_i32;
    for b in 0..5 {
        last = (last << 1) | (bits77[72 + b] & 1) as i32;
    }
    out[12] = (last << 1) | copied_last_tx as i32;
    out
}

/// The spare 78th bit of a decoded message — see
/// [`pack77_to_symbols_flagged`]. `q65_decode.f90:321`:
/// `iflagdec=iand(dat4(13),1)`.
pub fn unpack_flag(symbols: &[i32; 13]) -> bool {
    symbols[12] & 1 == 1
}

/// Convert a 77-bit [`ApHint`] into the 13-symbol GF(64) `(mask,
/// values)` pair that the QRA decoder's masking step
/// (`_q65_mask` in the C reference) consumes.
///
/// The hint is first projected to the 77-bit Wsjt77 layout via
/// [`ApHint::build_bits`]. We then extend it to 78 bits, locking the
/// spare bit (LSB of symbol 12) to 0 whenever the hint carries any AP
/// information at all, as WSJT-X's iaptypes do outside Q65 Pileup mode
/// (`apmask(75:78) = 1`). Pileup mode can set that bit — see
/// [`ap_hint_to_q65_mask_for`].
///
/// Pack-into-symbols layout matches [`pack77_to_symbols`]: 12 × 6
/// bits + 1 × 5 bits left-shifted by one with the LSB acting as
/// the padding slot.
pub fn ap_hint_to_q65_mask(hint: &ApHint) -> ([i32; 13], [i32; 13]) {
    ap_hint_to_q65_mask_for(hint, false)
}

/// [`ap_hint_to_q65_mask`] under WSJT-X 3.2's **Q65 Pileup** policy when
/// `pileup` is set: a hint naming both callsigns and nothing after them
/// (`q65_ap.f90`'s iaptype 3, `MyCall DxCall ???`) leaves the 78th bit
/// free, since a reply may carry the "copied last Tx" flag
/// (`if(.not.lq65pileup) apmask(78)=1`). Every other shape locks it to 0
/// either way, as upstream's iaptypes 1, 2 and 4-6 do.
pub fn ap_hint_to_q65_mask_for(hint: &ApHint, pileup: bool) -> ([i32; 13], [i32; 13]) {
    // Upstream builds Q65's AP by `ft8apset` (`q65_decode.f90`): no `/P`, no hash from a caller.
    let hint = &hint.i3_1_calls_only();
    let (mut mask77, mut values77) = hint.build_bits(77);
    // Extend to 78 bits, locking the padding bit (= 0) whenever any
    // AP info is present.
    let iaptype3 = hint.call1.as_deref().is_some_and(|c| c != "CQ")
        && hint.call2.is_some()
        && hint.grid.is_none()
        && hint.report.is_none();
    let lock_padding = if hint.has_info() && !(pileup && iaptype3) {
        1
    } else {
        0
    };
    mask77.push(lock_padding);
    values77.push(0);

    let mut mask_syms = [0_i32; 13];
    let mut value_syms = [0_i32; 13];
    for i in 0..13 {
        let mut m = 0_i32;
        let mut v = 0_i32;
        for b in 0..6 {
            m = (m << 1) | (mask77[6 * i + b] & 1) as i32;
            v = (v << 1) | (values77[6 * i + b] & 1) as i32;
        }
        mask_syms[i] = m;
        value_syms[i] = v;
    }
    (mask_syms, value_syms)
}

/// Inverse of [`pack77_to_symbols`]: extract a 77-bit WSJT message
/// from the 13-symbol decoder output. The LSB of `symbols[12]` — the
/// spare 78th bit, see [`unpack_flag`] — is not part of the message.
pub fn unpack_symbols_to_bits77(symbols: &[i32; 13]) -> [u8; 77] {
    let mut bits = [0_u8; 77];
    for i in 0..12 {
        let s = symbols[i];
        for b in 0..6 {
            bits[6 * i + b] = ((s >> (5 - b)) & 1) as u8;
        }
    }
    // bits 72..77 are the top 5 bits of symbol 12; the LSB is the flag.
    let s = symbols[12];
    for b in 0..5 {
        // Bit positions 5..1 of the 6-bit symbol value (the LSB / bit
        // 0 is the spare bit).
        bits[72 + b] = ((s >> (5 - b)) & 1) as u8;
    }
    bits
}

/// Q65 [`MessageCodec`] — wire-compatible with [`Wsjt77Message`] at
/// the human-readable level (Q65 transmits standard FT-style
/// callsign / grid / report messages and free text), but advertises
/// the Q65-specific CRC-12 width as metadata.
///
/// The 77-bit ↔ 13-symbol conversion (which is the Q65-specific
/// piece) lives as free functions in this module
/// ([`pack77_to_symbols`] / [`unpack_symbols_to_bits77`]) and is
/// invoked from the protocol's tx / rx paths, not through this trait.
#[derive(Copy, Clone, Debug, Default)]
pub struct Q65Message;

impl MessageCodec for Q65Message {
    type Unpacked = String;
    /// Q65 carries the same 77-bit WSJT payload as FT8 / FT4 / FST4.
    const PAYLOAD_BITS: u32 = 77;
    /// Q65 protects the payload with a CRC-12 (vs the 14-bit CRC
    /// FT8/FT4 use). The CRC sits inside the QRA codec — see
    /// [`crate::fec::qra::Q65Codec`].
    const CRC_BITS: u32 = 12;

    fn pack(&self, fields: &MessageFields) -> Option<Vec<u8>> {
        // The 77-bit format FT8/FT4/FST4 use; `genq65.f90` additionally rewrites a
        // grid `RR73` to the acknowledgement (a no-op since `pack77` packs it so).
        let mut bits = Wsjt77Message.pack(fields)?;
        let mut arr: [u8; 77] = bits.as_slice().try_into().ok()?;
        q65_rr73_fixup(&mut arr);
        bits.copy_from_slice(&arr);
        Some(bits)
    }

    fn unpack(&self, payload: &[u8], ctx: &DecodeContext) -> Option<Self::Unpacked> {
        if payload.len() != 77 {
            return None;
        }
        let mut buf = [0u8; 77];
        buf.copy_from_slice(payload);

        if let Some(any) = ctx.callsign_hash_table.as_ref()
            && let Some(ht) = any.downcast_ref::<CallsignHashTable>()
        {
            return wsjt77::unpack77_with_hash(&buf, ht);
        }
        wsjt77::unpack77(&buf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rpt15(bits: &[u8; 77]) -> u32 {
        bits[RPT15].iter().fold(0, |a, &b| (a << 1) | b as u32)
    }

    #[test]
    fn rr73_is_the_explicit_acknowledgement_as_genq65_sends_it() {
        let ft8 = wsjt77::pack77("K1ABC", "JA1ABC", "RR73").unwrap();
        assert_eq!(
            rpt15(&ft8),
            EXPLICIT_RR73,
            "pack77 packs RR73 as the acknowledgment since v3.3.0-beta3"
        );
        // The fixup still rewrites a grid RR73 (as <= 3.2 senders transmitted it).
        let mut grid = ft8;
        for (i, bit) in grid[RPT15].iter_mut().enumerate() {
            *bit = ((GRID_RR73 >> (14 - i)) & 1) as u8;
        }
        q65_rr73_fixup(&mut grid);
        assert_eq!(rpt15(&grid), EXPLICIT_RR73);
        let q65 = pack77_q65("K1ABC", "JA1ABC", "RR73").unwrap();
        assert_eq!(rpt15(&q65), EXPLICIT_RR73);
        assert_eq!(wsjt77::unpack77(&q65).as_deref(), Some("K1ABC JA1ABC RR73"));
        let via_codec = Q65Message
            .pack(&MessageFields {
                call1: Some("K1ABC".into()),
                call2: Some("JA1ABC".into()),
                grid: Some("RR73".into()),
                ..MessageFields::default()
            })
            .unwrap();
        assert_eq!(via_codec.as_slice(), &q65[..]);
        // Everything else passes through untouched.
        for rpt in ["RRR", "73", "FN42", "-15", "R+05", ""] {
            assert_eq!(
                pack77_q65("K1ABC", "JA1ABC", rpt),
                wsjt77::pack77("K1ABC", "JA1ABC", rpt),
                "{rpt}"
            );
        }
    }

    #[test]
    fn pack_unpack_roundtrip_random_bits() {
        // Round-trip every distinct bit pattern we care about: zero,
        // all-ones, and a deterministic pseudo-random pattern. The
        // padding bit (LSB of symbol 12) gets discarded on unpack so
        // the original 77 bits must come back unchanged.
        let cases: Vec<[u8; 77]> = vec![
            [0u8; 77],
            [1u8; 77],
            // Pseudo-random bit pattern.
            std::array::from_fn(|i| (((i * 31) ^ 0x55) & 1) as u8),
        ];
        for bits in cases {
            let symbols = pack77_to_symbols(&bits);
            // Each symbol must be a valid GF(64) value (0..64).
            for (k, s) in symbols.iter().enumerate() {
                assert!(*s >= 0 && *s < 64, "symbol[{k}] = {s} out of range");
            }
            let back = unpack_symbols_to_bits77(&symbols);
            assert_eq!(back, bits, "77-bit roundtrip failed");
        }
    }

    #[test]
    fn last_symbol_has_zero_lsb_after_pack() {
        // The pack function must always zero-pad the LSB so that the
        // 13th symbol stays in 0..64 even when bits77[72..77] is all
        // ones.
        let mut bits = [0u8; 77];
        for b in 72..77 {
            bits[b] = 1;
        }
        let symbols = pack77_to_symbols(&bits);
        // Top 5 bits set, LSB zero → 0b111110 = 62.
        assert_eq!(symbols[12], 62);
        assert_eq!(symbols[12] & 1, 0, "LSB padding bit must be 0");
    }

    #[test]
    fn message_codec_pack_matches_wsjt77() {
        // Q65Message must produce byte-identical packed output to
        // Wsjt77Message (Q65 reuses the format unchanged).
        let fields = MessageFields {
            call1: Some("CQ".to_string()),
            call2: Some("JA1ABC".to_string()),
            grid: Some("PM95".to_string()),
            ..Default::default()
        };
        let q65 = Q65Message.pack(&fields).expect("Q65 pack must succeed");
        let wsjt = Wsjt77Message
            .pack(&fields)
            .expect("Wsjt77 pack must succeed");
        assert_eq!(q65, wsjt);
        assert_eq!(q65.len(), 77);
    }

    #[test]
    fn unpack_roundtrip_preserves_message_text() {
        // Pack a standard message → convert to symbols → convert
        // back → unpack: the human-readable string must round-trip.
        let fields = MessageFields {
            call1: Some("CQ".to_string()),
            call2: Some("K1ABC".to_string()),
            grid: Some("FN42".to_string()),
            ..Default::default()
        };
        let bits = Q65Message.pack(&fields).expect("pack");
        let bits77: [u8; 77] = bits.try_into().expect("77-bit length");
        let symbols = pack77_to_symbols(&bits77);
        let back = unpack_symbols_to_bits77(&symbols);
        let text = Q65Message
            .unpack(&back, &DecodeContext::default())
            .expect("unpack");
        assert_eq!(text, "CQ K1ABC FN42");
    }

    #[test]
    fn payload_and_crc_bit_widths() {
        assert_eq!(<Q65Message as MessageCodec>::PAYLOAD_BITS, 77);
        assert_eq!(<Q65Message as MessageCodec>::CRC_BITS, 12);
    }

    #[test]
    fn ap_hint_empty_yields_no_locked_symbols() {
        // An empty hint (no calls / grid / report) must produce an
        // all-zero mask — the decoder should fall back to plain BP.
        let hint = ApHint::new();
        let (mask, values) = ap_hint_to_q65_mask(&hint);
        assert_eq!(mask, [0; 13], "empty hint must mask nothing");
        assert_eq!(values, [0; 13], "empty hint values irrelevant but zeroed");
    }

    #[test]
    fn ap_hint_with_call1_locks_first_29_bits() {
        // ApHint with call1 = "CQ" sets bits 0..29 known. Mapped
        // into 13 symbols, that means: full 6-bit mask on syms
        // 0..3, then the top 5 bits of sym 4 (29 = 4*6 + 5).
        let hint = ApHint::new().with_call1("CQ");
        let (mask, _) = ap_hint_to_q65_mask(&hint);
        assert_eq!(mask[0], 0x3F, "sym 0 must be fully locked (bits 0..6)");
        assert_eq!(mask[1], 0x3F, "sym 1 must be fully locked (bits 6..12)");
        assert_eq!(mask[2], 0x3F, "sym 2 must be fully locked (bits 12..18)");
        assert_eq!(mask[3], 0x3F, "sym 3 must be fully locked (bits 18..24)");
        // sym 4: bits 24..30, only bits 24..29 known (5 of 6).
        assert_eq!(mask[4], 0b111110, "sym 4 must lock its top 5 bits");
        assert_eq!(mask[5], 0, "sym 5 (bits 30..36) untouched without call2");
    }

    #[test]
    fn ap_hint_padding_bit_is_locked_when_info_present() {
        // Whenever AP info exists, the padding bit (LSB of sym 12)
        // must be locked to 0 — matches WSJT-X's apmask(75:78) = 1
        // pattern in q65_ap.f90 iaptype 1/2.
        let hint = ApHint::new().with_call1("CQ");
        let (mask, values) = ap_hint_to_q65_mask(&hint);
        assert_eq!(mask[12] & 1, 1, "sym 12 LSB (= padding bit) must be locked");
        assert_eq!(values[12] & 1, 0, "padding bit value must be 0");
    }

    #[test]
    fn ap_hint_round_trip_preserves_known_bits() {
        // Build a hint, convert to symbols, and verify the resulting
        // (mask, value) pair on the same payload as the encoder
        // produces matches the locked positions.
        let fields = MessageFields {
            call1: Some("CQ".to_string()),
            call2: Some("K1ABC".to_string()),
            grid: Some("FN42".to_string()),
            ..Default::default()
        };
        let bits77 = Q65Message.pack(&fields).expect("pack");
        let bits77_arr: [u8; 77] = bits77.try_into().expect("77-bit length");
        let encoded_syms = pack77_to_symbols(&bits77_arr);

        let hint = ApHint::new()
            .with_call1("CQ")
            .with_call2("K1ABC")
            .with_grid("FN42");
        let (mask, values) = ap_hint_to_q65_mask(&hint);

        // Wherever the mask is non-zero, the locked bits must agree
        // with the encoded symbols.
        for k in 0..13 {
            let m = mask[k];
            let v = values[k];
            let actual = encoded_syms[k];
            assert_eq!(
                v & m,
                actual & m,
                "sym {k}: AP value {v:06b} mismatches encoded {actual:06b} under mask {m:06b}"
            );
        }
    }

    /// Q65's RR73 AP lock is what `genq65` sends (`pack77_q65`), not the grid 32373
    /// (`q65_ap.f90` `mrr73` = `PACK77_TYPE1_RR73_TAIL` in v3.3.0-beta4).
    #[test]
    fn rr73_ap_lock_matches_what_genq65_sends() {
        let hint = ApHint::new()
            .with_call1("K1ABC")
            .with_call2("JA1ABC")
            .with_report("RR73");
        let sent = pack77_q65("K1ABC", "JA1ABC", "RR73").unwrap();
        let (mask, values) = ap_hint_to_q65_mask(&hint);
        let bit = |syms: &[i32; 13], i: usize| ((syms[i / 6] >> (5 - i % 6)) & 1) as u8;
        for i in 58..77 {
            assert_eq!(bit(&mask, i), 1, "bit {i} locked");
            assert_eq!(bit(&values, i), sent[i], "bit {i} vs pack77_q65");
        }
    }
}
