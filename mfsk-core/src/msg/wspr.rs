//! WSPR 50-bit message codec.
//!
//! Ports `lib/wsprd/wsprd_utils.c` (unpack) and `lib/wsprd/wsprsim_utils.c`
//! (pack) from WSJT-X. The 50-bit payload carries one of three message
//! types:
//!
//! | Type | Contents                       | n1 (28 bit) | n2 (22 bit) |
//! |------|--------------------------------|-------------|-------------|
//! | 1    | 6-char callsign + grid4 + dBm  | packed call | grid+power  |
//! | 2    | prefix/suffix callsign + dBm   | packed call | prefix+type |
//! | 3    | hashed call + grid6 + dBm      | packed grid6| hash+type   |
//!
//! Type discrimination happens on the decode side: `ntype = (n2 & 127) - 64`.
//! Valid "power-in-dBm" values (0, 3, 7, 10, …, 60) mark Type 1; other
//! positive ntype is Type 2; negative ntype is Type 3.
//!
//! All three types pack (`pack_message`, a port of `wspr_pack_message`) and unpack
//! (`unpack`, a port of `wsprd`'s `unpk_`, the text WSJT-X prints).
//!
//! The decoded representation is a `WsprMessage` enum so callers can
//! distinguish the types; the convenience `to_string()` impl yields the
//! familiar `"CALL GRID DBM"` tuple layout that WSPRnet expects.

use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use core::fmt;

const POWERS: &[i32] = &[
    0, 3, 7, 10, 13, 17, 20, 23, 27, 30, 33, 37, 40, 43, 47, 50, 53, 57, 60,
];

/// Decoded WSPR message payload.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum WsprMessage {
    /// Standard Type-1 message: 6-char callsign, 4-char grid, transmit power.
    Type1 {
        callsign: String,
        grid: String,
        power_dbm: i32,
    },
    /// Type-2 prefix/suffix callsign (e.g. `PJ4/K1ABC 37`).
    Type2 {
        /// Fully reconstructed callsign with the prefix or suffix baked in
        /// (`"PJ4/K1ABC"`, `"K1ABC/7"`, etc).
        callsign: String,
        power_dbm: i32,
    },
    /// Type-3 hashed callsign + 6-char grid. The hash is exposed raw so
    /// callers with a compatible WSPR hash table can resolve it.
    Type3 {
        /// 15-bit callsign hash derived from `nhash(callsign, 146)` at TX.
        callsign_hash: u32,
        /// 6-character Maidenhead locator.
        grid6: String,
        power_dbm: i32,
    },
}

impl WsprMessage {
    /// The text `wsprd` prints for this message (the `call_loc_pow` of
    /// `wsprd_utils.c:353,364,398`, written to `decoded.txt` / `ALL_WSPR.TXT` by
    /// `wsprd.c:1535,1553`).
    ///
    /// The power is two characters wide (`%2d`), so 0, 3 and 7 dBm carry a
    /// leading space: `K1ABC FN42  3`. A Type 3 call is a 15-bit hash on the
    /// air. `resolved` is the call the receiver's table holds for that hash
    /// (`wsprd`'s `hashtab`, filled by every Type 1 / Type 2 decode,
    /// [`WsprCallsignTable`](crate::wspr::WsprCallsignTable)): `Some` prints
    /// `<K1ABC> FN42LX 37` (`wsprd_utils.c:390-392`), `None` prints `<...>`
    /// (`:394`, `%5s` of `"<...>"`), as does [`fmt::Display`]. The
    /// argument is ignored for Types 1 and 2.
    pub fn render(&self, resolved: Option<&str>) -> String {
        match self {
            WsprMessage::Type1 {
                callsign,
                grid,
                power_dbm,
            } => format!("{} {} {:>2}", callsign, grid, power_dbm),
            WsprMessage::Type2 {
                callsign,
                power_dbm,
            } => format!("{} {:>2}", callsign, power_dbm),
            WsprMessage::Type3 {
                grid6, power_dbm, ..
            } => match resolved {
                Some(call) => format!("<{}> {} {:>2}", call, grid6, power_dbm),
                None => format!("<...> {} {:>2}", grid6, power_dbm),
            },
        }
    }
}

/// [`WsprMessage::render`] with the hash unresolved: `wsprd` for a Type 3
/// whose call it has not heard.
impl fmt::Display for WsprMessage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.render(None))
    }
}

// ─────────────────────────────────────────────────────────────────────────
// Character tables
// ─────────────────────────────────────────────────────────────────────────

/// 37-entry table used by callsign/grid unpacking — digits, uppercase
/// letters, and space. Matches `c[]` in `wsprd_utils.c::unpackcall`.
const CHAR37: &[u8; 37] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ ";

fn callsign_char_code(ch: u8) -> Option<u8> {
    match ch {
        b'0'..=b'9' => Some(ch - b'0'),
        b'A'..=b'Z' => Some(ch - b'A' + 10),
        b' ' => Some(36),
        _ => None,
    }
}

fn locator_char_code(ch: u8) -> Option<u8> {
    match ch {
        b'0'..=b'9' => Some(ch - b'0'),
        b'A'..=b'R' => Some(ch - b'A'),
        b' ' => Some(36),
        _ => None,
    }
}

// ─────────────────────────────────────────────────────────────────────────
// Pack / unpack 50 bits ↔ (n1, n2)
// ─────────────────────────────────────────────────────────────────────────

/// Pack (n1, n2) into 50 bits laid out across 7 bytes + 1 bit.
/// Byte layout matches `wsprsim_utils.c`:
/// ```text
/// data[0]=n1[27..20]  data[1]=n1[19..12]  data[2]=n1[11..4]
/// data[3]=n1[3..0]<<4 | n2[21..18]
/// data[4]=n2[17..10]  data[5]=n2[9..2]    data[6]=n2[1..0]<<6
/// ```
pub fn pack50(n1: u32, n2: u32) -> [u8; 7] {
    [
        ((n1 >> 20) & 0xff) as u8,
        ((n1 >> 12) & 0xff) as u8,
        ((n1 >> 4) & 0xff) as u8,
        (((n1 & 0x0f) << 4) | ((n2 >> 18) & 0x0f)) as u8,
        ((n2 >> 10) & 0xff) as u8,
        ((n2 >> 2) & 0xff) as u8,
        (((n2 & 0x03) << 6) & 0xff) as u8,
    ]
}

/// Inverse of [`pack50`]: 7-byte packed word → (n1, n2).
/// Tolerates the 7th byte carrying only the top 2 bits.
pub fn unpack50(data: &[u8; 7]) -> (u32, u32) {
    let mut n1: u32 = (data[0] as u32) << 20;
    n1 |= (data[1] as u32) << 12;
    n1 |= (data[2] as u32) << 4;
    n1 |= ((data[3] >> 4) & 0x0f) as u32;

    let mut n2: u32 = ((data[3] & 0x0f) as u32) << 18;
    n2 |= (data[4] as u32) << 10;
    n2 |= (data[5] as u32) << 2;
    n2 |= ((data[6] >> 6) & 0x03) as u32;

    (n1, n2)
}

// ─────────────────────────────────────────────────────────────────────────
// Callsign + grid packing (Type 1)
// ─────────────────────────────────────────────────────────────────────────

/// Encode a callsign into a 28-bit integer. Returns `None` if the callsign
/// doesn't fit the compressed form (must be ≤ 6 chars with a digit in
/// position 1 or 2, and only A-Z / 0-9 / space).
///
/// Thin wrapper over [`crate::msg::callsign28::pack_call28`] — WSPR
/// shares this encoding with JT9/JT65 (`crate::msg::jt72`), both
/// tracing to WSJT-X's `packjt.f90::packcall` (called from
/// `wsprcode/wspr_old_subs.f90` too, not just the JT65/JT9 message
/// layer). WSPR has no CQ/QRZ/DE special-token layer (Type-1 WSPR
/// messages are always callsign+grid+power), so there's nothing to
/// check above the shared core here, unlike [`crate::msg::jt72::pack_call`].
pub fn pack_call(callsign: &str) -> Option<u32> {
    crate::msg::callsign28::pack_call28(callsign, |c| callsign_char_code(c).map(u32::from))
}

/// Unpack a 28-bit callsign integer. Returns `None` for the "reserved"
/// range (≥ 262_177_560) that WSJT-X treats as non-Type-1.
pub fn unpack_call(ncall: u32) -> Option<String> {
    crate::msg::callsign28::unpack_call28(ncall)
}

/// Pack a 4-char grid and transmit power into a 22-bit integer.
pub fn pack_grid4_power(grid: &str, power_dbm: i32) -> Option<u32> {
    let bytes = grid.as_bytes();
    if bytes.len() != 4 {
        return None;
    }
    let g0 = locator_char_code(bytes[0])? as u32;
    let g1 = locator_char_code(bytes[1])? as u32;
    let g2 = locator_char_code(bytes[2])? as u32;
    let g3 = locator_char_code(bytes[3])? as u32;
    let m = (179 - 10 * g0 - g2) * 180 + 10 * g1 + g3;
    Some(m * 128 + (power_dbm as u32) + 64)
}

/// Unpack the 22-bit grid+power integer. Returns `(grid, ntype)` where
/// `ntype = (n2 & 127) - 64` — the caller decides whether `ntype` names a
/// Type 1 dBm value, a Type 2 suffix count, or a Type 3 negative tag.
pub fn unpack_grid(ngrid_full: u32) -> Option<(String, i32)> {
    let ntype = (ngrid_full & 127) as i32 - 64;
    let ngrid = ngrid_full >> 7;
    if ngrid >= 32_400 {
        return None;
    }
    let dlat = (ngrid % 180) as i32 - 90;
    let mut dlong = (ngrid / 180) as i32 * 2 - 180 + 2;
    if dlong < -180 {
        dlong += 360;
    }
    if dlong > 180 {
        dlong += 360;
    }
    let nlong = (60.0 * (180.0 - dlong as f64) / 5.0) as i32;
    let ln1 = nlong / 240;
    let ln2 = (nlong - 240 * ln1) / 24;

    let nlat = (60.0 * (dlat + 90) as f64 / 2.5) as i32;
    let la1 = nlat / 240;
    let la2 = (nlat - 240 * la1) / 24;

    let mut grid = [b'0'; 4];
    grid[0] = CHAR37[(10 + ln1) as usize];
    grid[2] = CHAR37[ln2 as usize];
    grid[1] = CHAR37[(10 + la1) as usize];
    grid[3] = CHAR37[la2 as usize];
    Some((core::str::from_utf8(&grid).ok()?.to_string(), ntype))
}

// ─────────────────────────────────────────────────────────────────────────
// Public encode / decode entry points
// ─────────────────────────────────────────────────────────────────────────

/// Pack a Type-1 WSPR message (callsign + 4-char grid + power in dBm) into
/// 50 bits, stored MSB-first across a 50-element `[u8; 50]` of 0/1 values —
/// the form required by [`crate::fec::ConvFano`]'s encode path.
pub fn pack_type1(callsign: &str, grid: &str, power_dbm: i32) -> Option<[u8; 50]> {
    if !POWERS.contains(&power_dbm) {
        return None;
    }
    let n1 = pack_call(callsign)?;
    let n2 = pack_grid4_power(grid, power_dbm)?;
    let bytes = pack50(n1, n2);
    let mut bits = [0u8; 50];
    for i in 0..50 {
        let byte = bytes[i / 8];
        bits[i] = (byte >> (7 - (i % 8))) & 1;
    }
    Some(bits)
}

/// `wsprd_utils.c:unpackcall` (`:154-199`): the six-character call slot of `n1`, as the bytes
/// `wsprd` leaves in its 13-byte `callsign` buffer. Leading blanks are dropped, the rest padded to
/// six with blanks, and then **every** blank becomes a NUL (`:190-195`), so a blank inside the slot
/// leaves a NUL with characters after it. `None` for `n1 >= 262177560` (`:196-198`).
///
/// Unlike [`unpack_call`] it takes every slot `wsprd` takes: a digit in the second position
/// (`K11ABC`) or a blank before a letter (`K1 ABC`), which only noise produces.
fn unpackcall_wsprd(n1: u32) -> Option<[u8; 6]> {
    if n1 >= 262_177_560 {
        return None;
    }
    let c = |i: u32| CHAR37[i as usize];
    let mut n = n1;
    let mut tmp = [b' '; 6];
    tmp[5] = c(n % 27 + 10);
    n /= 27;
    tmp[4] = c(n % 27 + 10);
    n /= 27;
    tmp[3] = c(n % 27 + 10);
    n /= 27;
    tmp[2] = c(n % 10);
    n /= 10;
    tmp[1] = c(n % 36);
    n /= 36;
    tmp[0] = c(n);
    let start = tmp[..5].iter().position(|&b| b != b' ').unwrap_or(5);
    let mut buf = [0u8; 6];
    for (i, b) in buf.iter_mut().enumerate() {
        *b = match tmp.get(start + i) {
            Some(&ch) if ch != b' ' => ch,
            _ => 0,
        };
    }
    Some(buf)
}

/// The C string at the start of `b`: up to the first NUL.
fn c_str(b: &[u8]) -> &str {
    let end = b.iter().position(|&x| x == 0).unwrap_or(b.len());
    core::str::from_utf8(&b[..end]).unwrap_or("")
}

/// Add a prefix or suffix to a callsign according to the 16-bit
/// `nprefix` field carried in Type-2 messages. Ports
/// `wsprd_utils.c::unpackpfx` (`:235-289`).
///
/// * `nprefix < 60000` → prefix of 1-3 chars, packed base-37, the part after the last blank
///   (`:259` `strrchr(pfx, ' ')`; a blank prefix leaves `/CALL`)
/// * `60000 ≤ nprefix ≤ 60035` → single-char digit/letter suffix
/// * `60036 ≤ nprefix ≤ 60125` → two-digit suffix
///
/// `nc = nprefix - 60000` is an `int` (`:265`, since v3.3.0-beta6 `ffa884606`; a `char` before,
/// which wrapped a field past 60255 into a valid suffix), and what lies outside `0..=125` is
/// refused (`:283`).
fn apply_prefix(nprefix: u32, base_call: &str) -> Option<String> {
    let call = if nprefix < 60_000 {
        let mut n = nprefix;
        let mut pfx = [b' '; 3];
        for p in pfx.iter_mut().rev() {
            *p = CHAR37[(n % 37) as usize];
            n /= 37;
        }
        let start = pfx.iter().rposition(|&b| b == b' ').map_or(0, |i| i + 1);
        format!(
            "{}/{}",
            core::str::from_utf8(&pfx[start..]).ok()?,
            base_call
        )
    } else {
        let nc = nprefix - 60_000;
        match nc {
            0..=9 => format!("{}/{}", base_call, (b'0' + nc as u8) as char),
            10..=35 => format!("{}/{}", base_call, (b'A' + (nc - 10) as u8) as char),
            36..=125 => format!(
                "{}/{}{}",
                base_call,
                (b'0' + ((nc - 26) / 10) as u8) as char,
                (b'0' + ((nc - 26) % 10) as u8) as char
            ),
            _ => return None,
        }
    };
    // `format_checked` into the 13-byte `callsign` (`:260-261`): twelve characters at most.
    (call.len() < 13).then_some(call)
}

/// Unpack 50 info bits into a [`WsprMessage`], as `wsprd`'s `unpk_` does
/// (`wsprd_utils.c:324-405`). `None` is what `unpk_` answers with a non-zero return
/// (`noprint`): the decode is neither printed nor written to `ALL_WSPR.TXT`.
///
/// `ntype == 63` (a 22-bit field whose low seven bits are 127) is reserved: `unpk_` returns 1
/// for it since v3.3.0-beta6 (`ffa884606`; before, 0 with an empty message), and so does this.
///
/// Measured against `unpk_` itself on `tests/fixtures/wsprd_unpack_beta11.tsv` by
/// `tests/wsprd_unpack.rs`.
pub fn unpack(bits: &[u8; 50]) -> Option<WsprMessage> {
    // Pack bit vector back into the 7-byte word format unpack50 expects.
    let mut data = [0u8; 7];
    for i in 0..50 {
        if bits[i] & 1 != 0 {
            data[i / 8] |= 1 << (7 - (i % 8));
        }
    }
    let (n1, n2) = unpack50(&data);

    // `unpk_` needs the call slot and the grid slot to unpack for every type (`:330-331`).
    let call_buf = unpackcall_wsprd(n1)?;
    let (grid, ntype) = unpack_grid(n2)?;
    let callsign = c_str(&call_buf);

    // Type 3: negative ntype → hashed callsign + grid6 (`:372-403`). The six-character grid
    // travels in the call slot rotated by one (`wqencode.f90:46`); `unpk_` rebuilds it as
    // `buf[5]` followed by the first five bytes of the buffer (`:376-378`, `"%.1s%.*s"` of
    // `callsign+5` and `callsign`), which, past a NUL, reads the bytes after it.
    if ntype < 0 {
        let power_dbm = -(ntype + 1);
        let mut grid6 = String::new();
        if call_buf[5] != 0 {
            grid6.push(call_buf[5] as char);
        }
        grid6.push_str(c_str(&call_buf[..5]));
        // `unpk_` prints a Type 3 only if its power is one WSPR sends (0, 3, 7 mod 10), its
        // locator starts with two letters and two digits (`:380-386`; the fourth and fifth
        // characters go unchecked: `<PA0SKT/2> JO33 40`), and it is not `ntype == -64`, which
        // "show up as A000AA grids" (`:403`) and are what Fano's all-zero path decodes to.
        let nu = power_dbm % 10;
        let b = grid6.as_bytes();
        let at = |i: usize| b.get(i).copied().unwrap_or(0);
        let sane = matches!(nu, 0 | 3 | 7)
            && at(0).is_ascii_alphabetic()
            && at(1).is_ascii_alphabetic()
            && at(2).is_ascii_digit()
            && at(3).is_ascii_digit()
            && ntype != -64;
        if !sane {
            return None;
        }
        // ihash = (n2 - ntype - 64) / 128 = n2 >> 7 (`:389`).
        return Some(WsprMessage::Type3 {
            callsign_hash: n2 >> 7,
            grid6,
            power_dbm,
        });
    }

    // Type 1 test: nu = ntype % 10 ∈ {0,3,7} AND ntype ≤ 62 (`:349-351`).
    if ntype <= 62 {
        let nu = ntype % 10;
        if nu == 0 || nu == 3 || nu == 7 {
            return Some(WsprMessage::Type1 {
                callsign: callsign.into(),
                grid,
                power_dbm: ntype,
            });
        }
        // Type 2: positive ntype but power-digit not in {0,3,7}.
        // nadd encodes "this is a compound call" — recover by
        //   n3 = n2 / 128 + 32768 * (nadd - 1)
        //   actual_dbm = ntype - nadd
        let nadd = if nu > 7 {
            nu - 7
        } else if nu > 3 {
            nu - 3
        } else {
            nu
        };
        let n3 = (n2 >> 7) + 32_768 * (nadd as u32 - 1);
        let full_call = apply_prefix(n3, callsign)?;
        let power_dbm = ntype - nadd;
        // Plausibility: the recovered power digit must land on {0,3,7,10} (`:367`).
        let pu = power_dbm.rem_euclid(10);
        if pu != 0 && pu != 3 && pu != 7 {
            return None;
        }
        return Some(WsprMessage::Type2 {
            callsign: full_call,
            power_dbm,
        });
    }

    None
}

/// What `wsprd`'s OSD acceptance block makes of an OSD codeword before it consults the hash
/// table (`wsprd.c:1437-1469`), which unpacks it its own way and not through `unpk_`.
#[cfg(all(feature = "wspr", any(feature = "fft-rustfft", feature = "fft-extern")))]
pub(crate) enum OsdProbe {
    /// `unpackcall`, `unpackgrid` or `unpackpfx` failed: the C `break`s out of the DT
    /// peak-up loop for this block size.
    Break,
    /// Not a Type 1 / Type 2 message (`ntype` outside `0..=62`): neither accepted nor a
    /// reason to stop.
    Skip,
    /// What the table is asked about: a Type 1 call and grid, or a Type 2 call with its
    /// prefix or suffix. The power is carried but not looked at.
    Candidate(WsprMessage),
}

/// The C's unpacking in the OSD acceptance block, see [`OsdProbe`].
#[cfg(all(feature = "wspr", any(feature = "fft-rustfft", feature = "fft-extern")))]
pub(crate) fn osd_probe(bits: &[u8; 50]) -> OsdProbe {
    let mut data = [0u8; 7];
    for i in 0..50 {
        if bits[i] & 1 != 0 {
            data[i / 8] |= 1 << (7 - (i % 8));
        }
    }
    let (n1, n2) = unpack50(&data);
    let Some(call_buf) = unpackcall_wsprd(n1) else {
        return OsdProbe::Break;
    };
    let Some((grid, ntype)) = unpack_grid(n2) else {
        return OsdProbe::Break;
    };
    if !(0..=62).contains(&ntype) {
        return OsdProbe::Skip;
    }
    let callsign = c_str(&call_buf);
    let nu = ntype % 10;
    if nu == 0 || nu == 3 || nu == 7 {
        return OsdProbe::Candidate(WsprMessage::Type1 {
            callsign: callsign.into(),
            grid,
            power_dbm: ntype,
        });
    }
    let nadd = if nu > 7 {
        nu - 7
    } else if nu > 3 {
        nu - 3
    } else {
        nu
    };
    let n3 = (n2 >> 7) + 32_768 * (nadd as u32 - 1);
    match apply_prefix(n3, callsign) {
        Some(full_call) => OsdProbe::Candidate(WsprMessage::Type2 {
            callsign: full_call,
            power_dbm: ntype - nadd,
        }),
        None => OsdProbe::Break,
    }
}

// ─────────────────────────────────────────────────────────────────────────
// pack_message: wqencode (types 1, 2 and 3)
// ─────────────────────────────────────────────────────────────────────────

/// What [`pack_message`] returns: `wspr_pack_message`'s payload and `ntype`.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub struct WsprPacked {
    /// The 50 information bits, one per element, MSB first (the layout of
    /// [`pack_type1`]).
    pub bits: [u8; 50],
    /// `ntype`: the rounded power (0..=60) for type 1,
    /// `power + 1 + nadd` for type 2, `-(power + 1)` for type 3.
    pub ntype: i32,
    /// Type 3 only: the call between `<` and `>`, as typed (what is hashed;
    /// not one of `wspr_pack_message`'s outputs, the encoder needs it).
    pub hashed_call: Option<String>,
}

/// Why [`pack_message`] refused a text. `wspr_pack_message` (v3.3.0-beta11) returns one failure value, `WSPR_PACK_INVALID`; the variants are this crate's classification of
/// the reason, in the order the C checks them (the text's shape, then the power, then the fields).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum WsprPackError {
    /// The text is not a message: empty, a blank first character, 23 characters or more, a NUL, fewer than two fields or more than three, or the field count its form does not
    /// take (`CALL GRID4 DBM` and `<CALL> GRID DBM` have three, `PFX/CALL DBM` and `CALL/SFX DBM` two).
    NotWsprMessage,
    /// The call does not pack: a base call of 3 to 6 characters, or a compound `PFX/CALL` (prefix of up to 3 characters) / `CALL/SFX` (suffix of 1 or 2), or a character in
    /// a hashed `<CALL>` that is not a letter, a digit or `/`.
    BadCall,
    /// The locator is not `AA00..RR99` (type 1), or not 4 or 6 characters of `AA00..RR99` and `AA..XX` (type 3).
    BadGrid,
    /// The power (the last field) is missing, or is not an optionally signed decimal integer in `int`'s range.
    BadPower,
    /// A hashed call that begins with `<` but does not end with `>`, or is shorter than `<X>`.
    UnclosedHashedCall,
    /// A hashed `<CALL>` of more than 14 characters with its brackets.
    CallTooLong,
}

impl core::fmt::Display for WsprPackError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::NotWsprMessage => {
                "not a WSPR message (CALL GRID4 DBM, PFX/CALL DBM, CALL/SFX DBM or <CALL> GRID6 DBM)"
            }
            Self::BadCall => "the callsign cannot be packed",
            Self::BadGrid => "the grid locator cannot be packed",
            Self::BadPower => "the power is missing or not an integer",
            Self::UnclosedHashedCall => "a '<' without a closing '>'",
            Self::CallTooLong => "a hashed callsign of more than 12 characters",
        })
    }
}

impl core::error::Error for WsprPackError {}

/// `nhash(key, len, 146) & 0x7fff` as `wspr_pack_message` (`lib/wsprd/wspr_pack.c`) calls it
/// (`lib/wsprd/nhash.c`, `lib/lookup3.c:160` `wsjt_hashlittle`, Jenkins lookup3).
pub(crate) fn hash15(key: &[u8]) -> u32 {
    fn rot(x: u32, k: u32) -> u32 {
        x.rotate_left(k)
    }
    let mut a = 0xdead_beefu32
        .wrapping_add(key.len() as u32)
        .wrapping_add(146);
    let mut b = a;
    let mut c = a;
    let mut k = key;
    while k.len() > 12 {
        let w = |i: usize| u32::from_le_bytes([k[i], k[i + 1], k[i + 2], k[i + 3]]);
        a = a.wrapping_add(w(0));
        b = b.wrapping_add(w(4));
        c = c.wrapping_add(w(8));
        a = a.wrapping_sub(c);
        a ^= rot(c, 4);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a);
        b ^= rot(a, 6);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b);
        c ^= rot(b, 8);
        b = b.wrapping_add(a);
        a = a.wrapping_sub(c);
        a ^= rot(c, 16);
        c = c.wrapping_add(b);
        b = b.wrapping_sub(a);
        b ^= rot(a, 19);
        a = a.wrapping_add(c);
        c = c.wrapping_sub(b);
        c ^= rot(b, 4);
        b = b.wrapping_add(a);
        k = &k[12..];
    }
    if k.is_empty() {
        return c & 0x7fff;
    }
    for (i, &byte) in k.iter().enumerate() {
        let v = u32::from(byte) << (8 * (i % 4));
        match i / 4 {
            0 => a = a.wrapping_add(v),
            1 => b = b.wrapping_add(v),
            _ => c = c.wrapping_add(v),
        }
    }
    c ^= b;
    c = c.wrapping_sub(rot(b, 14));
    a ^= c;
    a = a.wrapping_sub(rot(c, 11));
    b ^= a;
    b = b.wrapping_sub(rot(a, 25));
    c ^= b;
    c = c.wrapping_sub(rot(b, 16));
    a ^= c;
    a = a.wrapping_sub(rot(c, 4));
    b ^= a;
    b = b.wrapping_sub(rot(a, 14));
    c ^= b;
    c = c.wrapping_sub(rot(b, 24));
    c & 0x7fff
}

// ─────────────────────────────────────────────────────────────────────────
// pack_message: wspr_pack_message (v3.3.0-beta11, `lib/wsprd/wspr_pack.c`)
//
// Ported from `lib/wsprd/wspr_pack.c` (`f28bd7b43`), the one packer `wsprd`, `wsprsim` and the Fortran generators (`genwspr` through `wqencode`) share since v3.3.0-beta11. It replaces
// rc1's `wqencode` (Fortran list-directed reads that abort, buffers read past their end) and `wsprsim_utils.c`'s: **a malformed text is refused**, and every text it packs
// packs to the same bits for every caller.
// ─────────────────────────────────────────────────────────────────────────

/// `bits` (MSB first) of the 50-bit payload `n1` (28 bits), `n2` (22 bits) make: `wspr_pack_message`'s `bytes[0..7]`.
fn bits_of(n1: u32, n2: u32) -> [u8; 50] {
    let bytes = pack50(n1, n2);
    let mut bits = [0u8; 50];
    for (i, b) in bits.iter_mut().enumerate() {
        *b = (bytes[i / 8] >> (7 - (i % 8))) & 1;
    }
    bits
}

/// `call_code`: a digit is its value, a capital letter `10 + index`, a blank 36, anything else refused.
fn call_code(c: u8) -> Option<u32> {
    match c {
        b'0'..=b'9' => Some(u32::from(c - b'0')),
        b'A'..=b'Z' => Some(u32::from(c - b'A') + 10),
        b' ' => Some(36),
        _ => None,
    }
}

/// `pack_call_field`: the mixed-radix callsign field (`37 * 36 * 10 * 27 * 27 * 27`). A rotated Type 3 locator also fits it. The caller has checked every code.
fn pack_call_field(field: &[u8; 6]) -> u32 {
    let code = |c: u8| call_code(c).unwrap_or(0);
    let mut n = code(field[0]);
    n = n * 36 + code(field[1]);
    n = n * 10 + code(field[2]);
    for &c in &field[3..6] {
        n = n * 27 + code(c).wrapping_sub(10);
    }
    n
}

/// `pack_base_call`: a call of 3 to 6 characters; the on-air aliases `3DA0..` (as `3D0..`) and `3X<letter>..` (as `Q<letter>..`) of packjt's callsign encoding.
fn pack_base_call(call: &[u8]) -> Option<u32> {
    let len = call.len();
    if !(3..=6).contains(&len) {
        return None;
    }
    let mut field = [b' '; 6];
    if call.starts_with(b"3DA0") {
        field[..3].copy_from_slice(b"3D0");
        field[3..len - 1].copy_from_slice(&call[4..]);
    } else if call.starts_with(b"3X") && call[2].is_ascii_uppercase() {
        field[0] = b'Q';
        field[1..len - 1].copy_from_slice(&call[2..]);
    } else {
        let start = usize::from(!call[2].is_ascii_digit() && call[1].is_ascii_digit());
        if start + len > field.len() {
            return None;
        }
        field[start..start + len].copy_from_slice(call);
    }
    // (`pack_message` upper-cases the call field before it gets here: beta13, `76207a835`)
    let second = call_code(field[1])?;
    call_code(field[0])?;
    if second >= 36 || !field[2].is_ascii_digit() {
        return None;
    }
    if field[3..]
        .iter()
        .any(|&c| call_code(c).is_none_or(|v| v < 10))
    {
        return None;
    }
    Some(pack_call_field(&field))
}

/// `pack_compound`: `PFX/CALL` (a prefix of up to 3 characters) or `CALL/SFX` (a suffix of 1 or 2 characters). Returns `(n1, grid, offset)`.
fn pack_compound(call: &[u8], slash: usize) -> Option<(u32, u32, i32)> {
    let (head, suffix) = (&call[..slash], &call[slash + 1..]);
    if suffix.is_empty() || slash == 0 {
        return None;
    }
    if suffix.len() <= 2 {
        let base = pack_base_call(head)?;
        let mut code = call_code(suffix[0])?;
        if code >= 36 {
            return None;
        }
        if suffix.len() == 2 {
            // Codes below /10 overlap the single-letter suffixes.
            if !suffix[0].is_ascii_digit() || suffix[0] == b'0' || !suffix[1].is_ascii_digit() {
                return None;
            }
            code = 26 + 10 * code + u32::from(suffix[1] - b'0');
        }
        Some((base, 60000 - 32768 + code, 2))
    } else {
        if head.len() > 3 {
            return None;
        }
        let base = pack_base_call(suffix)?;
        let mut prefix = 0u32;
        for _ in head.len()..3 {
            prefix = prefix * 37 + 36;
        }
        for &c in head {
            let code = call_code(c)?;
            if code >= 36 {
                return None;
            }
            prefix = prefix * 37 + code;
        }
        Some((base, prefix % 32768, 1 + i32::from(prefix >= 32768)))
    }
}

/// `valid_grid4`: `AA00` to `RR99`.
fn valid_grid4(g: &[u8]) -> bool {
    (b'A'..=b'R').contains(&g[0])
        && (b'A'..=b'R').contains(&g[1])
        && g[2].is_ascii_digit()
        && g[3].is_ascii_digit()
}

/// `pack_hashed`: `<CALL>` of up to 12 characters and a 4 or 6-character locator, rotated into the callsign field (an omitted subsquare stays a blank). Returns `(n1, hash)`.
fn pack_hashed(call: &[u8], grid: &[u8]) -> Result<(u32, u32), WsprPackError> {
    if call.len() < 3 || call[call.len() - 1] != b'>' {
        return Err(WsprPackError::UnclosedHashedCall);
    }
    if call.len() > 14 {
        return Err(WsprPackError::CallTooLong);
    }
    for &c in &call[1..call.len() - 1] {
        if call_code(c).is_none() && c != b'/' {
            return Err(WsprPackError::BadCall);
        }
    }
    if grid.len() != 4 && grid.len() != 6 {
        return Err(WsprPackError::BadGrid);
    }
    let mut normalized = [b' '; 6];
    for (d, &s) in normalized.iter_mut().zip(grid) {
        *d = s.to_ascii_uppercase();
    }
    if !valid_grid4(&normalized) {
        return Err(WsprPackError::BadGrid);
    }
    if grid.len() == 6 && !normalized[4..6].iter().all(|c| (b'A'..=b'X').contains(c)) {
        return Err(WsprPackError::BadGrid);
    }
    // Omitted subsquares stay blanks in the rotated locator.
    let rotated = [
        normalized[1],
        normalized[2],
        normalized[3],
        normalized[4],
        normalized[5],
        normalized[0],
    ];
    Ok((pack_call_field(&rotated), hash15(&call[1..call.len() - 1])))
}

/// `pack_power`: an optionally signed decimal integer (anything else is refused), clamped to 0..=60 and moved to the nearest power a WSPR transmission can carry
/// (`+ {0, -1, 1, 0, -1, 2, 1, 0, -1, 1}[dbm % 10]`: 38 is sent as 37, 58 as 57, 61 as 60).
fn pack_power(text: &[u8]) -> Option<i32> {
    let digits = match text.first() {
        Some(b'-' | b'+') => &text[1..],
        _ => text,
    };
    if digits.is_empty() || !digits.iter().all(u8::is_ascii_digit) {
        return None;
    }
    // `strtol` out of `long`'s range is `ERANGE`, and anything outside `int` is refused: both are a refusal here.
    let value: i64 = core::str::from_utf8(text).ok()?.parse().ok()?;
    let dbm = i32::try_from(value).ok()?.clamp(0, 60);
    const ADJUSTMENT: [i32; 10] = [0, -1, 1, 0, -1, 2, 1, 0, -1, 1];
    Some(dbm + ADJUSTMENT[(dbm % 10) as usize])
}

/// Pack a WSPR message text, as WSJT-X v3.3.0-beta11's `wspr_pack_message` does.
///
/// Forms (the text is split on blanks, trailing blanks dropped, at most 22 characters; the call field, and only it, is upper-cased first, before the form is chosen, so that `k1abc`, `pj4/k1abc` and `<k1abc>` are packed
/// (and hashed) as their upper-case spellings, as WSJT-X v3.3.0-beta13 does (`76207a835`; beta11 did not fold, and the caller had to)):
///
/// - type 1, `CALL GRID4 DBM`: `ntype` is the power;
/// - type 2, `PFX/CALL DBM` or `CALL/SFX DBM`: `ntype = power + offset` (1 or 2);
/// - type 3, `<CALL> GRID DBM` (the grid of 4 or 6 characters): the call is sent as a 15-bit hash, `ntype = -(power + 1)`.
///
/// The power is an optionally signed decimal integer, clamped to 0..=60 and rounded to a power WSPR can send (38 is sent as 37, 58 as 57, 61 as 60). **A malformed text is
/// refused** (`wspr_pack_message` returns `WSPR_PACK_INVALID`): a missing or non-numeric power, a call that does not pack, a locator outside `AA00..RR99`, a blank or a tab where a
/// field should be, a fourth field. The error says which kind; upstream says only "invalid".
///
/// Ported from `lib/wsprd/wspr_pack.c:145-199` (v3.3.0-beta13; `f28bd7b43`, `76207a835`) with `pack_base_call`, `pack_compound`, `pack_hashed`, `pack_power`, `pack_call_field`, and
/// `nhash(call, len, 146)` (`lib/wsprd/nhash.c`) for the hash. Before beta11 this was a port of rc1's `wqencode` and reproduced its Fortran faults.
pub fn pack_message(text: &str) -> Result<WsprPacked, WsprPackError> {
    let bytes = text.as_bytes();
    let mut length = bytes.len();
    while length > 0 && bytes[length - 1] == b' ' {
        length -= 1;
    }
    // `length >= sizeof text` (23), a leading blank, an embedded NUL
    if length == 0 || length >= 23 || bytes[0] == b' ' || bytes[..length].contains(&0) {
        return Err(WsprPackError::NotWsprMessage);
    }
    // At most three fields, split on blanks only (a tab is part of a field).
    let fields: Vec<&[u8]> = bytes[..length]
        .split(|&b| b == b' ')
        .filter(|f| !f.is_empty())
        .collect();
    if fields.len() > 3 || fields.len() < 2 {
        return Err(WsprPackError::NotWsprMessage);
    }
    let count = fields.len();
    let mut ntype = pack_power(fields[count - 1]).ok_or(WsprPackError::BadPower)?;

    // `for (char *c = call; *c; ++c) *c = upper(*c);` (beta13, `76207a835`): before the type is chosen and before the hash is taken
    let call_upper = fields[0].to_ascii_uppercase();
    let call = &call_upper[..];
    let (n, grid, hashed_call);
    if call[0] == b'<' {
        if count != 3 {
            return Err(WsprPackError::NotWsprMessage);
        }
        let (n1, hash) = pack_hashed(call, fields[1])?;
        (n, grid) = (n1, hash);
        ntype = -(ntype + 1);
        hashed_call = Some(String::from_utf8_lossy(&call[1..call.len() - 1]).into_owned());
    } else if let Some(slash) = call.iter().position(|&b| b == b'/') {
        if count != 2 {
            return Err(WsprPackError::NotWsprMessage);
        }
        let (n1, g, offset) = pack_compound(call, slash).ok_or(WsprPackError::BadCall)?;
        (n, grid) = (n1, g);
        ntype += offset;
        hashed_call = None;
    } else {
        if count != 3 {
            return Err(WsprPackError::NotWsprMessage);
        }
        let loc = fields[1];
        if loc.len() != 4 || !valid_grid4(loc) {
            return Err(WsprPackError::BadGrid);
        }
        n = pack_base_call(call).ok_or(WsprPackError::BadCall)?;
        grid = (179 - 10 * u32::from(loc[0] - b'A') - u32::from(loc[2] - b'0')) * 180
            + 10 * u32::from(loc[1] - b'A')
            + u32::from(loc[3] - b'0');
        hashed_call = None;
    }
    let m = 128 * grid + (ntype + 64) as u32;
    Ok(WsprPacked {
        bits: bits_of(n, m),
        ntype,
        hashed_call,
    })
}

// ─────────────────────────────────────────────────────────────────────────
// MessageCodec trait impl
// ─────────────────────────────────────────────────────────────────────────

use crate::engine::{DecodeContext, MessageCodec, MessageFields};

#[derive(Copy, Clone, Debug, Default)]
pub struct Wspr50Message;

impl MessageCodec for Wspr50Message {
    type Unpacked = WsprMessage;
    const PAYLOAD_BITS: u32 = 50;
    const CRC_BITS: u32 = 0;

    fn pack(&self, fields: &MessageFields) -> Option<Vec<u8>> {
        let call = fields.call1.as_deref()?;
        let grid = fields.grid.as_deref()?;
        let power = fields.report?; // re-using MessageFields.report for dBm
        let bits = pack_type1(call, grid, power)?;
        Some(bits.to_vec())
    }

    fn unpack(&self, payload: &[u8], _ctx: &DecodeContext) -> Option<Self::Unpacked> {
        if payload.len() != 50 {
            return None;
        }
        let mut buf = [0u8; 50];
        buf.copy_from_slice(payload);
        unpack(&buf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn type1_roundtrip_callsign() {
        let bits = pack_type1("K1ABC", "FN42", 37).expect("pack");
        let m = unpack(&bits).expect("unpack");
        assert_eq!(
            m,
            WsprMessage::Type1 {
                callsign: "K1ABC".into(),
                grid: "FN42".into(),
                power_dbm: 37,
            }
        );
    }

    #[test]
    fn type1_roundtrip_with_digit_in_second_slot() {
        // Callsigns with digit at position 1 (e.g. "K9AN") shift into the
        // "right-aligned" form, which is a known WSJT-X pack-call path.
        let bits = pack_type1("K9AN", "EN50", 33).expect("pack");
        let m = unpack(&bits).expect("unpack");
        match m {
            WsprMessage::Type1 {
                callsign,
                grid,
                power_dbm,
            } => {
                assert_eq!(callsign, "K9AN");
                assert_eq!(grid, "EN50");
                assert_eq!(power_dbm, 33);
            }
            other => panic!("expected Type 1, got {:?}", other),
        }
    }

    #[test]
    fn invalid_power_rejected() {
        assert!(pack_type1("K1ABC", "FN42", 42).is_none());
    }

    #[test]
    fn invalid_grid_rejected() {
        // Grid chars beyond 'R' are out of WSJT's locator alphabet.
        assert!(pack_type1("K1ABC", "SS01", 37).is_none());
    }

    #[test]
    fn unpack_rejects_reserved_call_range() {
        // n1 values ≥ 262177560 have no Type-1 interpretation; when ntype
        // looks like a Type 1 dBm we bail out to None.
        let bits = {
            let mut b = [0u8; 50];
            // Set n1 = all ones = 0x0fff_ffff (28-bit) → well into reserved.
            let n1 = 0x0fff_ffffu32;
            let n2 = pack_grid4_power("FN42", 37).unwrap();
            let bytes = pack50(n1, n2);
            for i in 0..50 {
                b[i] = (bytes[i / 8] >> (7 - (i % 8))) & 1;
            }
            b
        };
        // Should not produce Type 1 — either None or Type 2/3.
        if let Some(WsprMessage::Type1 { .. }) = unpack(&bits) {
            panic!("shouldn't be Type 1");
        }
    }

    #[test]
    fn type2_single_char_suffix() {
        // Port WSJT-X's single-char-suffix encoding for `K1ABC/7` at 37 dBm
        // and verify our `unpack` reverses it:
        //   encode:
        //     base_call = "K1ABC"
        //     m_local   = 60000 - 32768 + 7 = 27239
        //     nadd_enc  = 1
        //     ntype     = power + 1 + nadd_enc = 39
        //     n2        = 128 * m_local + ntype + 64 = 3_486_695
        //   decode:
        //     nu        = 39 % 10 = 9 → nadd_dec = 9 - 7 = 2
        //     n3        = n2>>7 + 32768*(nadd_dec - 1) = 27239 + 32768 = 60007
        //     → apply_prefix(60007) → "K1ABC/7", power = 39 - 2 = 37
        let n1 = pack_call("K1ABC").expect("pack call");
        let m_local = 60_000 - 32_768 + 7; // 27239
        let ntype = 37 + 1 + 1; // 39
        let n2 = 128 * m_local + (ntype + 64);
        let bytes = pack50(n1, n2);
        let mut bits = [0u8; 50];
        for i in 0..50 {
            bits[i] = (bytes[i / 8] >> (7 - (i % 8))) & 1;
        }
        let m = unpack(&bits).expect("unpack");
        assert_eq!(
            m,
            WsprMessage::Type2 {
                callsign: "K1ABC/7".into(),
                power_dbm: 37,
            }
        );
    }

    #[test]
    fn type2_prefix_pj4() {
        // Port WSJT-X's prefix encoding for `PJ4/K1ABC` at 37 dBm:
        //   prefix "PJ4" → packed as base-37 digits, length 3
        //     start m = 0 (3-char prefix base)
        //     for each char: m = 37*m + nc
        //       P (25) → 25
        //       J (19) → 25*37 + 19 = 944
        //       4  (4) → 944*37 + 4 = 34932
        //     m > 32768 → m -= 32768 = 2164, nadd_enc = 1
        //   ntype = power + 1 + nadd_enc = 39
        //   n2 = 128 * 2164 + ntype + 64 = 277095
        //   decode:
        //     nu = 39 % 10 = 9 → nadd_dec = 2
        //     n3 = 2164 + 32768 = 34932 → < 60000 → prefix path
        //     "PJ4" recovered
        let n1 = pack_call("K1ABC").expect("pack call");
        let m_local = {
            let mut m: u32 = 0;
            for &ch in b"PJ4" {
                let nc = match ch {
                    b'0'..=b'9' => ch - b'0',
                    b'A'..=b'Z' => ch - b'A' + 10,
                    _ => 36,
                };
                m = 37 * m + nc as u32;
            }
            assert!(m > 32_768, "PJ4 should land above 32768");
            m - 32_768
        };
        let ntype = 37 + 1 + 1;
        let n2 = 128 * m_local + (ntype + 64);
        let bytes = pack50(n1, n2);
        let mut bits = [0u8; 50];
        for i in 0..50 {
            bits[i] = (bytes[i / 8] >> (7 - (i % 8))) & 1;
        }
        let m = unpack(&bits).expect("unpack");
        assert_eq!(
            m,
            WsprMessage::Type2 {
                callsign: "PJ4/K1ABC".into(),
                power_dbm: 37,
            }
        );
    }

    #[test]
    fn type3_hashed_call_grid6() {
        // Build a Type-3 message: hash=12345, grid6="FN42LX", power=27.
        // Encoding:
        //   grid6_rotated = "N42LXF"   (last-5 + first char)
        //   n1 = pack_call(grid6_rotated)
        //   ntype = -(power + 1) = -28
        //   n2 = 128*hash + ntype + 64  (i.e. (n2 & 127) - 64 == -28)
        let hash = 12_345u32;
        let grid6 = "FN42LX";
        let power = 27i32;
        let rotated = {
            let b = grid6.as_bytes();
            format!(
                "{}{}",
                core::str::from_utf8(&b[1..6]).unwrap(),
                b[0] as char
            )
        };
        assert_eq!(rotated, "N42LXF");
        // Hmm — "N42LXF" has a digit at position 1 (char '4'), which
        // pack_call handles (right-aligned digit form not triggered).
        // Verify pack_call accepts the rotated grid6.
        let n1 = pack_call(&rotated).expect("pack call(grid6)");
        let ntype: i32 = -(power + 1); // -28
        // n2 = 128*hash + (ntype + 64) where ntype + 64 = 36, all positive
        let n2 = hash * 128 + (ntype + 64) as u32;
        let bytes = pack50(n1, n2);
        let mut bits = [0u8; 50];
        for i in 0..50 {
            bits[i] = (bytes[i / 8] >> (7 - (i % 8))) & 1;
        }
        let m = unpack(&bits).expect("unpack");
        assert_eq!(
            m,
            WsprMessage::Type3 {
                callsign_hash: hash,
                grid6: grid6.into(),
                power_dbm: power,
            }
        );
    }

    #[test]
    fn pack50_unpack50_all_bits() {
        let n1 = 0x0deadb3u32;
        let n2 = 0x001abcdu32 & 0x003f_ffff;
        let bytes = pack50(n1, n2);
        let (rn1, rn2) = unpack50(&bytes);
        assert_eq!(rn1, n1);
        assert_eq!(rn2, n2);
    }
}
