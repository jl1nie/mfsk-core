// SPDX-License-Identifier: GPL-3.0-only
//! Q65 a-priori candidate-codeword generator.
//!
//! Builds the same 206-codeword (411 for a `/R` or `/P` DX call) "full AP list" that
//! `lib/qra/q65/q65_set_list.f90` (WSJT-X v3.3.0-beta13) emits — every standard
//! exchange a known callsign pair could legally produce, encoded
//! through the Q65 FEC and ready to feed
//! [`crate::fec::qra::Q65Codec::decode_with_codeword_list`].
//!
//! The list comprises:
//!
//! - `MYCALL HISCALL` (bare exchange)
//! - `MYCALL HISCALL RRR` / `RR73` / `73` (acknowledgements)
//! - `CQ HISCALL HISGRID4` and `MYCALL HISCALL HISGRID4` (when a
//!   grid is supplied)
//! - 200-entry SNR ladder — alternating `±SS` and `R±SS` for every
//!   SNR in `-50..=49`
//! - for a standard `HISCALL` with a `/R` or `/P` suffix (`stdcall_suffix`,
//!   `b01a9cbc2`, `c5d9cd941`): `CQ HISCALL` (207), `<MYCALL> HISCALL` +
//!   nothing / `RRR` / `RR73` / `73` (208-211; 208 only when `MYCALL` is
//!   standard), and when `MYCALL` is standard `MYCALL <HISCALL>` + the same
//!   200-entry ladder (212-411, no ±30 dB cut-off, unlike FT8's a8)
//!
//! A nonstandard `MYCALL` or `HISCALL` takes the hashed shapes of the Fortran
//! (`<MYCALL> HISCALL ...`, `MYCALL <HISCALL> ...`). As in beta13 a message
//! already listed is listed once (no grid: candidate 5 is `CQ HISCALL`, and 6
//! and 207 repeat 1 and 5), and a message that does not pack, or falls back
//! to free text, is **not listed** (no placeholder slot: `ncw` counts the
//! listed ones, where beta4-beta11 kept `-1` slots).
//!
//! The contest-mode list, `q65_set_list2.f90`, is
//! [`super::contest::contest_codewords`].

use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;

use crate::fec::qra::Q65Codec;
use crate::fec::qra15_65_64::QRA15_65_64_IRR_E23;
use crate::msg::q65::pack77_to_symbols;
use crate::msg::q65::q65_rr73_fixup;
use crate::msg::wsjt77::{Pack77Options, has_rp_suffix, is_standard_callsign, pack77_message};

/// Hard cap matching `MAX_NCW` in the Fortran reference (206 up to v3.3.0-beta3, 411 since
/// beta4). Used both to size the returned `Vec` and to bound the generated list when
/// every template happens to pack successfully.
pub const MAX_AP_CODEWORDS: usize = 411;

/// The 206 entries every pair gets (`ncw` of `q65_set_list`, before the `/R` `/P` extension).
const BASE_AP_CODEWORDS: usize = 206;

/// Build the full AP candidate set for a known standard-callsign
/// pair. `his_grid` may be empty to skip the two grid-bearing
/// templates (i = 5 and i = 6).
///
/// Each entry is a 63-symbol GF(64) channel codeword — the same
/// shape [`crate::fec::qra::Q65Codec::decode_with_codeword_list`]
/// expects.
///
/// Returns an empty vector if `pack77` rejects every candidate (for
/// example because either callsign is unrepresentable).
pub fn standard_qso_codewords(my_call: &str, his_call: &str, his_grid: &str) -> Vec<[i32; 63]> {
    let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
    let mut out: Vec<[i32; 63]> = Vec::with_capacity(MAX_AP_CODEWORDS);
    let (my, his) = (my_call.trim(), his_call.trim());
    if his.is_empty() {
        return out; // `if(hiscall(1:1).eq. ' ') return`
    }
    // `stdcall_suffix`: a trailing /R or /P does not make a call nonstandard, a slash left does;
    // `is_standard_callsign` strips one suffix and refuses the rest.
    let (my_std, his_std) = (is_standard_callsign(my), is_standard_callsign(his));
    let grid4: String = his_grid.trim().chars().take(4).collect();

    // A standard call with a /R or /P suffix adds a CQ without a grid (207), `<MyCall> HisCall`
    // with nothing, RRR, RR73 or 73 (208-211; only RRR, RR73 and 73 when MyCall is nonstandard)
    // and, when MyCall is standard, `MyCall <HisCall>` with a report or R-report (212-411, as 7-206).
    let mut nlast = BASE_AP_CODEWORDS;
    if his_std && has_rp_suffix(his) {
        nlast = if my_std { MAX_AP_CODEWORDS } else { 211 };
    }
    let mut listed: Vec<alloc::string::String> = Vec::new();
    for i in 1..=nlast {
        if i == 208 && !my_std {
            continue;
        }
        // The report of the ladder entry `j` (7..=206): `-50 + (j-7)/2`, plain for odd `j`.
        let report = |j: usize| {
            let isnr = -50 + (j as i32 - 7) / 2;
            if j % 2 == 1 {
                format!("{isnr:+03}")
            } else {
                format!("R{isnr:+03}")
            }
        };
        let (plain, hashed_me, hashed_his) = (
            format!("{my} {his}"),
            format!("<{my}> {his}"),
            format!("{my} <{his}>"),
        );
        let mut msg = plain.clone();
        if !my_std {
            if i == 1 || i >= 6 {
                msg = hashed_me.clone();
            }
            if (2..=4).contains(&i) {
                msg = hashed_his.clone();
            }
        } else if !his_std {
            if i <= 4 || i == 6 {
                msg = hashed_me.clone();
            }
            if i >= 7 {
                msg = hashed_his.clone();
            }
        }
        let tail = |t: &str| format!("{msg} {t}");
        match i {
            2 => msg = tail("RRR"),
            3 => msg = tail("RR73"),
            4 => msg = tail("73"),
            5 if his_std => msg = format!("CQ {his} {grid4}"),
            5 => msg = format!("CQ {his}"),
            6 if his_std => msg = tail(&grid4),
            7..=206 => msg = tail(&report(i)),
            _ => {}
        }
        match i {
            207 => msg = format!("CQ {his}"),
            208..=211 => {
                msg = hashed_me.clone();
                match i {
                    209 => msg = format!("{msg} RRR"),
                    210 => msg = format!("{msg} RR73"),
                    211 => msg = format!("{msg} 73"),
                    _ => {}
                }
            }
            212.. => msg = format!("{hashed_his} {}", report(i - 205)),
            _ => {}
        }
        // `msg` is a blank-padded `character*37`: a missing grid leaves a trailing blank.
        let msg = msg.trim_end().to_string();
        // A message already in the list (no grid makes candidates 5 and 6 repeat 207 and 1) is
        // not listed again: a twin row ties the sync score at 1.0.
        if listed.contains(&msg) {
            continue;
        }
        // `genq65`, then "not a candidate: bad message, or a message that fell back to free
        // text": such a slot is not listed at all (`ncw` counts the listed ones).
        let Ok(p) = pack77_message(&msg, &Pack77Options::new()) else {
            continue;
        };
        if p.i3 == 0 && p.n3 == 0 {
            continue;
        }
        let mut bits = p.bits;
        q65_rr73_fixup(&mut bits);
        let info = pack77_to_symbols(&bits);
        let mut cw = [0_i32; 63];
        codec.encode(&info, &mut cw);
        out.push(cw);
        listed.push(msg);
    }

    debug_assert!(
        out.len() <= MAX_AP_CODEWORDS,
        "AP list overflowed MAX_AP_CODEWORDS"
    );
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::{DecodeContext, MessageCodec};
    use crate::msg::Q65Message;
    use crate::msg::q65::unpack_symbols_to_bits77;

    fn unpack_codeword(cw: &[i32; 63]) -> String {
        // The first 13 channel symbols of a systematic Q65 codeword
        // ARE the user info — there's no permutation in the
        // qra15_65_64_irr_e23 systematic encoding. unpack to get a
        // human-readable message.
        let mut info = [0_i32; 13];
        info.copy_from_slice(&cw[..13]);
        let bits77 = unpack_symbols_to_bits77(&info);
        Q65Message
            .unpack(&bits77, &DecodeContext::default())
            .unwrap_or_else(|| "<unparseable>".into())
    }

    #[test]
    fn standard_list_contains_expected_templates() {
        let cws = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");
        let messages: Vec<String> = cws.iter().map(unpack_codeword).collect();
        for expected in [
            "K1ABC JA1ABC",
            "K1ABC JA1ABC RRR",
            "K1ABC JA1ABC RR73",
            "K1ABC JA1ABC 73",
            "CQ JA1ABC PM95",
            "K1ABC JA1ABC PM95",
            "K1ABC JA1ABC -10",
            "K1ABC JA1ABC R-10",
            "K1ABC JA1ABC +05",
            "K1ABC JA1ABC R+25",
        ] {
            assert!(
                messages.iter().any(|m| m == expected),
                "missing expected template {expected:?}; first 12 = {:?}",
                &messages[..12.min(messages.len())]
            );
        }
    }

    #[test]
    fn standard_list_size_matches_reference() {
        // Standard-call pair with grid -> 4 + 2 grid + 200 SNR = 206.
        let with_grid = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");
        assert_eq!(with_grid.len(), BASE_AP_CODEWORDS);
        // No grid: candidate 5 is `CQ JA1ABC` and 6 repeats 1, which is listed once (beta13's
        // `mlist` check): 4 + 1 + 200 = 205.
        let no_grid = standard_qso_codewords("K1ABC", "JA1ABC", "");
        assert_eq!(no_grid.len(), BASE_AP_CODEWORDS - 1);
        assert_eq!(unpack_codeword(&no_grid[4]), "CQ JA1ABC");
    }

    /// The /R and /P entries 207-411 (`q65_set_list`, v3.3.0-beta13).
    #[test]
    fn suffix_dx_call_gets_the_extra_candidates() {
        let cws = standard_qso_codewords("JA1ABC", "K1ABC/R", "FN42");
        assert_eq!(cws.len(), MAX_AP_CODEWORDS);
        let t: Vec<String> = cws.iter().map(unpack_codeword).collect();
        // A hashed call reads back as `<...>` without a hash table.
        assert_eq!(t[0], "JA1ABC K1ABC/R");
        assert_eq!(t[206], "CQ K1ABC/R");
        assert_eq!(t[207], "<...> K1ABC/R");
        assert_eq!(t[208], "<...> K1ABC/R RRR");
        assert_eq!(t[209], "<...> K1ABC/R RR73");
        assert_eq!(t[210], "<...> K1ABC/R 73");
        // j = 7 (i = 212): -50, no +-30 dB cut-off here.
        assert_eq!(t[211], "JA1ABC <...> -50");
        assert_eq!(t[212], "JA1ABC <...> R-50");
        assert_eq!(t[410], "JA1ABC <...> R+49");

        // MyCall with a suffix too: `JA1ABC/P <K1ABC/P> -10` is no Type 1 message, so `genq65`
        // gives no candidate for the 200 ladder entries 212-411 and they are not listed. The
        // no-grid `CQ K1ABC/P` of 5 and 207 is listed once: 4 + 1 + 200 + 4 (208-211).
        let p = standard_qso_codewords("JA1ABC/P", "K1ABC/P", "");
        assert_eq!(p.len(), 4 + 1 + 200 + 4);
        assert_eq!(unpack_codeword(&p[205]), "<...> K1ABC/P");
        // MyCall nonstandard: 208 is skipped, 209-211 (RRR, RR73, 73) are added.
        let q = standard_qso_codewords("PJ4/K1ABC", "K1ABC/P", "FN42");
        let qt: Vec<String> = q.iter().map(unpack_codeword).collect();
        assert_eq!(
            qt,
            [
                "<...> K1ABC/P",
                "PJ4/K1ABC <...> RRR",
                "PJ4/K1ABC <...> RR73",
                "PJ4/K1ABC <...> 73",
                "CQ K1ABC/P FN42",
                "CQ K1ABC/P",
                "<...> K1ABC/P RRR",
                "<...> K1ABC/P RR73",
                "<...> K1ABC/P 73",
            ]
        );
        // A plain DX call stays at 206, and the extra candidates are the same bits as the
        // text packed directly.
        assert_eq!(standard_qso_codewords("JA1ABC", "K1ABC", "FN42").len(), 206);
        let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
        let mut bits = pack77_message("<JA1ABC> K1ABC/R RR73", &Pack77Options::new())
            .unwrap()
            .bits;
        q65_rr73_fixup(&mut bits);
        let mut cw = [0_i32; 63];
        codec.encode(&pack77_to_symbols(&bits), &mut cw);
        assert_eq!(cws[209], cw);
    }

    #[test]
    fn nothing_without_a_dx_call_and_no_slot_is_a_placeholder() {
        assert!(standard_qso_codewords("K1ABC", "", "PM95").is_empty());
        for (my, his) in [
            ("JA1ABC/P", "K1ABC/P"),
            ("PJ4/K1ABC", "K1ABC/R"),
            ("K1ABC", "PJ4/K1ABC"),
        ] {
            assert!(
                standard_qso_codewords(my, his, "FN42")
                    .iter()
                    .all(|cw| cw[0] >= 0),
                "{my} {his}"
            );
        }
    }

    #[test]
    fn distinct_callsign_pairs_yield_distinct_lists() {
        // Pin a basic uniqueness invariant: the codeword set for
        // (K1ABC, JA1ABC) must NOT equal the set for (K1ABC, JA9XYZ)
        // — protects against accidentally hashing call signs out of
        // the encoder.
        let a = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");
        let b = standard_qso_codewords("K1ABC", "JA9XYZ", "PM95");
        assert_eq!(a.len(), b.len());
        assert_ne!(a, b, "different call pairs produced identical AP lists");
    }
}
