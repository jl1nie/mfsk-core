// SPDX-License-Identifier: GPL-3.0-only
//! FT8 77-bit message decoder.
//!
//! Ported from WSJT-X `lib/77bit/packjt77.f90` (subroutines `unpack77`,
//! `unpack28`, `to_grid4`, `unpacktext77`).
//!
//! Only the most common message types are decoded:
//! - Type 0 n3=0 : Free text (71 bits → 13 chars)
//! - Type 1       : Standard (callsign + callsign + grid/report)
//! - Type 2       : Standard with /P suffix (EU VHF contest)
//! - Type 4       : One non-standard call + one hashed call
//!
//! For message types that require a hash table (22-bit hashed callsigns),
//! `<...>` is returned as a placeholder unless a [`CallsignHashTable`] is
//! provided via [`unpack77_with_hash`].

use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;

use super::hash_table::CallsignHashTable;

// ── Character sets (match WSJT-X packjt77.f90) ──────────────────────────────

/// c1 in Fortran: 37 chars for callsign position 1
const C1: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/";
/// c2: 36 chars for position 2
const C2: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
/// c3: 10 chars for position 3 (digit only)
const C3: &[u8] = b"0123456789";
/// c4: 27 chars for positions 4-6 (space + A-Z)
const C4: &[u8] = b" ABCDEFGHIJKLMNOPQRSTUVWXYZ";
/// c (38 chars) used for non-standard callsign in Type 4
const C38: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/";
/// 42-char alphabet for free-text messages
const FREE_TEXT: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./?";

/// US states + Canadian provinces + DX-region tags used by the ARRL
/// RTTY Roundup Type-3 message format. Mirrors WSJT-X
/// `packjt77.f90:240-258` `cmult` table (NUSCAN=171). Index 0 = "AL",
/// 4 = "CA", 20 = "MA", etc.; entries past index 71 are "X01"…"X99"
/// placeholders.
const RTTY_STATES: &[&str] = &[
    "AL", "AK", "AZ", "AR", "CA", "CO", "CT", "DE", "FL", "GA", "HI", "ID", "IL", "IN", "IA", "KS",
    "KY", "LA", "ME", "MD", "MA", "MI", "MN", "MS", "MO", "MT", "NE", "NV", "NH", "NJ", "NM", "NY",
    "NC", "ND", "OH", "OK", "OR", "PA", "RI", "SC", "SD", "TN", "TX", "UT", "VT", "VA", "WA", "WV",
    "WI", "WY", "NB", "NS", "QC", "ON", "MB", "SK", "AB", "BC", "NWT", "NF", "LB", "NU", "YT",
    "PEI", "DC", "DR", "FR", "GD", "GR", "OV", "ZH", "ZL", "X01", "X02", "X03", "X04", "X05",
    "X06", "X07", "X08", "X09", "X10", "X11", "X12", "X13", "X14", "X15", "X16", "X17", "X18",
    "X19", "X20", "X21", "X22", "X23", "X24", "X25", "X26", "X27", "X28", "X29", "X30", "X31",
    "X32", "X33", "X34", "X35", "X36", "X37", "X38", "X39", "X40", "X41", "X42", "X43", "X44",
    "X45", "X46", "X47", "X48", "X49", "X50", "X51", "X52", "X53", "X54", "X55", "X56", "X57",
    "X58", "X59", "X60", "X61", "X62", "X63", "X64", "X65", "X66", "X67", "X68", "X69", "X70",
    "X71", "X72", "X73", "X74", "X75", "X76", "X77", "X78", "X79", "X80", "X81", "X82", "X83",
    "X84", "X85", "X86", "X87", "X88", "X89", "X90", "X91", "X92", "X93", "X94", "X95", "X96",
    "X97", "X98", "X99",
];

/// ARRL Sections used by the Type-0.3 / 0.4 (Field Day) message format.
/// Mirrors WSJT-X `packjt77.f90:227-236` `csec` (NSEC=86), in order, so
/// the 7-bit `isec` field indexes it 1-based exactly as upstream does.
///
/// The length is load-bearing, not decorative: `packjt77.f90:338`
/// refuses the whole message when `isec` falls outside `1..=86`, and a
/// 7-bit field spans `0..=127` — so 42 of the 128 codes are invalid and
/// rejecting them is 33 % of the Field Day phantom surface.
pub(crate) const ARRL_SECTIONS: &[&str] = &[
    "AB", "AK", "AL", "AR", "AZ", "BC", "CO", "CT", "DE", "EB", "EMA", "ENY", "EPA", "EWA", "GA",
    "GH", "IA", "ID", "IL", "IN", "KS", "KY", "LA", "LAX", "NS", "MB", "MDC", "ME", "MI", "MN",
    "MO", "MS", "MT", "NC", "ND", "NE", "NFL", "NH", "NL", "NLI", "NM", "NNJ", "NNY", "TER", "NTX",
    "NV", "OH", "OK", "ONE", "ONN", "ONS", "OR", "ORG", "PAC", "PR", "QC", "RI", "SB", "SC", "SCV",
    "SD", "SDG", "SF", "SFL", "SJV", "SK", "SNJ", "STX", "SV", "TN", "UT", "VA", "VI", "VT", "WCF",
    "WI", "WMA", "WNY", "WPA", "WTX", "WV", "WWA", "WY", "DX", "PE", "NB",
];

// ── Token boundaries ─────────────────────────────────────────────────────────

pub(crate) const NTOKENS: u32 = 2_063_592;
pub(crate) const MAX22: u32 = 4_194_304;
const MAX_GRID4: u32 = 32_400;

// ── Internal helpers ─────────────────────────────────────────────────────────

/// Read `len` bits starting at `start` from `msg` (MSB first) into a u32.
fn read_bits(msg: &[u8], start: usize, len: usize) -> u32 {
    let mut n = 0u32;
    for i in start..start + len {
        n = (n << 1) | (msg[i] & 1) as u32;
    }
    n
}

// ── Text without `core::fmt` ─────────────────────────────────────────────────
//
// The unpack side builds its strings with these, not `format!`: `core::fmt` is about 4.5 KB on armv7a, and a decoder links
// `unpack77_fields` for its plausibility checks even when the caller renders nothing (`docs/notes/ICAP_FIT.md`). The output
// is the `format!` output, character for character (`unpack77_text_digest_is_the_recorded_one`).

/// Push `v` in decimal, zero-padded to at least `width` digits: `format!("{v:0width$}")` of an unsigned value.
fn push_dec(out: &mut String, mut v: u32, width: usize) {
    let mut d = [0u8; 10];
    let mut n = 0;
    loop {
        d[n] = b'0' + (v % 10) as u8;
        n += 1;
        v /= 10;
        if v == 0 {
            break;
        }
    }
    for _ in n..width {
        out.push('0');
    }
    for &c in d[..n].iter().rev() {
        out.push(c as char);
    }
}

/// [`push_dec`] into a new string.
fn dec(v: u32, width: usize) -> String {
    let mut s = String::new();
    push_dec(&mut s, v, width);
    s
}

/// `v` with an explicit sign and at least two digits: `format!("+{v:02}")` for `v >= 0`, `format!("{v:03}")` below (Rust
/// counts the `-` in the width: `-8` is `-08`).
fn signed2(v: i32) -> String {
    let mut s = String::from(if v >= 0 { "+" } else { "-" });
    push_dec(&mut s, v.unsigned_abs(), 2);
    s
}

/// Push the low `width` hex digits of `v`, upper case: `format!("{v:0width$X}")` of a value below `16^width`.
fn push_hex(out: &mut String, v: u32, width: usize) {
    for i in (0..width).rev() {
        out.push(char::from(
            b"0123456789ABCDEF"[((v >> (4 * i)) & 15) as usize],
        ));
    }
}

/// The parts concatenated.
fn cat(parts: &[&str]) -> String {
    let mut s = String::with_capacity(parts.iter().map(|p| p.len()).sum());
    for p in parts {
        s.push_str(p);
    }
    s
}

/// `<call>`.
fn bracketed(call: &str) -> String {
    cat(&["<", call, ">"])
}

/// Same as `read_bits` but returns u64 (for the 58-bit field in Type 4).
fn read_bits_u64(msg: &[u8], start: usize, len: usize) -> u64 {
    let mut n = 0u64;
    for i in start..start + len {
        n = (n << 1) | (msg[i] & 1) as u64;
    }
    n
}

/// Render a signal report the way WSJT-X does.
///
/// `packjt77.f90:504-505`:
///
/// ```fortran
/// write(crpt,'(i3.2)') isnr
/// if(crpt(1:1).eq.' ') crpt(1:1)='+'
/// ```
///
/// Fortran's `i3.2` is width 3 with a **minimum of two digits**, so
/// both signs come out two-digit: `-8` → `-08`, `8` → ` 08` → `+08`.
///
/// This existed inline at two call sites and got it wrong at both, in
/// a way that only showed on single-digit magnitudes: the positive
/// branch put `+` in a separate literal so `{:02}` padded the digits,
/// but the negative branch left `-` inside the formatted integer,
/// where Rust counts it toward the width — `-8` is already 2 wide, so
/// nothing was padded. Formatting the *magnitude* and prepending the
/// sign makes both branches the same shape and the bug unrepresentable.
///
/// Caught measuring FT8 recall against a real `jt9` build, where four
/// decodes looked like misses purely because of this (`W1FC F5BZB -8`
/// vs `-08`).
fn fmt_report(isnr: i32, ir: u8) -> String {
    let sign = if isnr >= 0 { '+' } else { '-' };
    let prefix = if ir == 1 { "R" } else { "" };
    let mut s = String::from(prefix);
    s.push(sign);
    push_dec(&mut s, isnr.unsigned_abs(), 2);
    s
}

/// Decode a 28-bit packed callsign token, as upstream's `unpack28_core`
/// (`packjt77.f90:1013-1096`, WSJT-X v3.2.0-rc1; the function is the same in
/// v3.3.0-beta1/beta2).
///
/// Returns the human-readable callsign, "DE", "QRZ", "CQ", "CQ NNN",
/// "CQ XXXX", or "<...>" when the token is a 22-bit hash that cannot be
/// resolved without a call-sign database (`hash22`, `:283-297`). A field in
/// 532444..`NTOKENS` is no token: upstream falls through to the 22-bit branch
/// with a negative hash, finds nothing and renders it `<...>` too.
///
/// `None` is upstream's `success=.false.`: a standard call that `callok`
/// (`:2438-2485`) refuses (`AB1`, `FN4`), or a call or CQ word with a blank
/// inside it (`:1088-1094`). rc1's `unpack77` then treats the bits as not a
/// valid message.
pub(crate) fn unpack28(n28: u32) -> Option<String> {
    unpack28_word(n28).map(|w| w.as_str().to_string())
}

/// [`unpack28`] in a fixed buffer: the one implementation, which [`unpack28`] and [`unpack77_ok`] (which renders nothing) read.
fn unpack28_word(n28: u32) -> Option<Word> {
    let w = unpack28_text(n28);
    let s = w.as_str();
    let ok = if n28 >= NTOKENS + MAX22 {
        callok(s)
    } else {
        // Specials and hashes: only the blank-inside test of `:1088` applies,
        // and `CQ_aaaa` is one word there (`_` is a blank only on output).
        match s.strip_prefix("CQ ") {
            Some(rest) => !rest.bytes().any(|c| c == b' '),
            None => !s.bytes().any(|c| c == b' '),
        }
    };
    ok.then_some(w)
}

/// `callok` (`packjt77.f90:2438-2485`), and `unpack28_core`'s refusal of a call with a
/// blank inside it (`:1088`).
pub(crate) fn callok(w: &str) -> bool {
    let b = w.as_bytes();
    let n = b.len();
    if n < 3 || b[0] == b'Q' {
        return false;
    }
    // a byte loop, not `contains` (`memchr`, 240 bytes of the armv7a FT4 image)
    if w.bytes().any(|c| c == b' ') {
        return false;
    }
    let i0 = (1..=n)
        .rev()
        .find(|&i| b[i - 1].is_ascii_digit())
        .unwrap_or(0);
    if i0 != 2 && i0 != 3 {
        return false;
    }
    let pfx = &b[..i0 - 1];
    let nlp = pfx.iter().filter(|c| c.is_ascii_alphabetic()).count();
    let ndp = pfx.iter().filter(|c| c.is_ascii_digit()).count();
    if nlp + ndp != pfx.len() || nlp == 0 {
        return false;
    }
    let ns = n - i0;
    if !(1..=3).contains(&ns) {
        return false;
    }
    b[i0..].iter().filter(|c| c.is_ascii_alphabetic()).count() >= ns
}

/// A call's text, ASCII, at most 11 bytes (type 4's call; a 28-bit field is at most 7, `CQ XXXX`): what [`unpack28_text`]
/// writes, so the checks read it without a `String`.
#[derive(Clone, Copy)]
pub(crate) struct Word {
    b: [u8; 11],
    n: u8,
}

impl Word {
    fn new() -> Self {
        Word { b: [0; 11], n: 0 }
    }

    /// The only write into `b`: every byte is ASCII (the alphabets above are), and `& 0x7f` keeps it so whatever is
    /// pushed, which is what lets [`as_str`](Self::as_str) skip UTF-8 validation.
    fn push(&mut self, bytes: &[u8]) {
        for &c in bytes {
            debug_assert!(c.is_ascii());
            self.b[self.n as usize] = c & 0x7f;
            self.n += 1;
        }
    }

    /// `bytes` with the blanks at either end left out (`str::trim` of ASCII).
    fn push_trimmed(&mut self, bytes: &[u8]) {
        let a = bytes.iter().position(|&c| c != b' ').unwrap_or(bytes.len());
        let z = bytes.iter().rposition(|&c| c != b' ').map_or(a, |i| i + 1);
        self.push(&bytes[a..z]);
    }

    /// The text. No UTF-8 validation (704 bytes of the armv7a FT8 image, `docs/notes/ICAP_FIT.md`): [`push`](Self::push) stores
    /// ASCII bytes only, and `b` starts zeroed.
    pub(crate) fn as_str(&self) -> &str {
        let b = &self.b[..self.n as usize];
        // SAFETY: every byte of `b` is below 0x80 (`push` masks it, `new` zeroes it), so `b` is ASCII and valid UTF-8.
        unsafe { core::str::from_utf8_unchecked(b) }
    }

    /// `CQ` or `CQ ...`: how `unpack77` and the standard type tell a CQ (`packjt77.f90:494,509,616`).
    fn is_cq(&self) -> bool {
        let s = self.as_str();
        s == "CQ" || s.starts_with("CQ ")
    }
}

/// [`unpack28`] without the `callok` / blank checks: the text of the field and
/// nothing else. Used by JTTY, whose call words are its own format and are
/// judged by `chkcall` there.
#[cfg_attr(not(feature = "jtty"), allow(dead_code))]
pub(crate) fn unpack28_unchecked(n28: u32) -> String {
    unpack28_text(n28).as_str().to_string()
}

fn unpack28_text(n28: u32) -> Word {
    let mut w = Word::new();
    if n28 < NTOKENS {
        match n28 {
            0 => w.push(b"DE"),
            1 => w.push(b"QRZ"),
            2 => w.push(b"CQ"),
            3..=1002 => {
                let v = n28 - 3;
                w.push(b"CQ ");
                w.push(&[
                    b'0' + (v / 100) as u8,
                    b'0' + (v / 10 % 10) as u8,
                    b'0' + (v % 10) as u8,
                ]);
            }
            _ => {
                // 1003..=532443: "CQ XXXX" (4-char directional CQ). The
                // n28 < NTOKENS check above also permits values 532444..
                // NTOKENS where i1 overflows C4 — bounds-check and fall
                // back to a placeholder.
                let n = n28 - 1003;
                let i1 = (n / (27 * 27 * 27)) as usize;
                let n = n % (27 * 27 * 27);
                let i2 = (n / (27 * 27)) as usize;
                let n = n % (27 * 27);
                let i3 = (n / 27) as usize;
                let i4 = (n % 27) as usize;
                if i1 >= C4.len() || i2 >= C4.len() || i3 >= C4.len() || i4 >= C4.len() {
                    w.push(b"<...>");
                } else {
                    w.push(b"CQ ");
                    w.push_trimmed(&[C4[i1], C4[i2], C4[i3], C4[i4]]);
                }
            }
        }
        return w;
    }

    let n = n28 - NTOKENS;
    if n < MAX22 {
        // 22-bit hash — no call-sign database available
        w.push(b"<...>");
        return w;
    }

    // Standard callsign: 6 characters from mixed alphabets
    let n = n - MAX22;
    let i1 = (n / (36 * 10 * 27 * 27 * 27)) as usize;
    let n = n % (36 * 10 * 27 * 27 * 27);
    let i2 = (n / (10 * 27 * 27 * 27)) as usize;
    let n = n % (10 * 27 * 27 * 27);
    let i3 = (n / (27 * 27 * 27)) as usize;
    let n = n % (27 * 27 * 27);
    let i4 = (n / (27 * 27)) as usize;
    let n = n % (27 * 27);
    let i5 = (n / 27) as usize;
    let i6 = (n % 27) as usize;

    if i1 >= C1.len()
        || i2 >= C2.len()
        || i3 >= C3.len()
        || i4 >= C4.len()
        || i5 >= C4.len()
        || i6 >= C4.len()
    {
        w.push(b"?????");
        return w;
    }
    w.push_trimmed(&[C1[i1], C2[i2], C3[i3], C4[i4], C4[i5], C4[i6]]);
    w
}

/// Decode a 28-bit packed callsign token, with hash table lookup.
fn unpack28_h(n28: u32, ht: &CallsignHashTable) -> Option<String> {
    if n28 >= NTOKENS {
        let n = n28 - NTOKENS;
        if n < MAX22 {
            // 22-bit hash — try table lookup
            if let Some(resolved) = ht.lookup22(n) {
                return Some(bracketed(resolved));
            }
            return Some("<...>".to_string());
        }
    }
    unpack28(n28)
}

/// Decode a 12-bit hash with table lookup.
fn resolve_hash12(n12: u32, ht: &CallsignHashTable) -> String {
    if let Some(call) = ht.lookup12(n12) {
        bracketed(call)
    } else {
        "<...>".to_string()
    }
}

/// [`resolve_hash12`] for the 22-bit hash the Type-5 message carries in
/// its second callsign field (`packjt77.f90:605` `hash22`).
///
fn resolve_hash22(n22: u32, ht: &CallsignHashTable) -> String {
    match ht.lookup22(n22) {
        Some(call) => bracketed(call),
        None => UNRESOLVED_HASH.to_string(),
    }
}

/// Decode a 15-bit Maidenhead grid square index.
/// The 5-bit power field of a WSPR-type message, in dBm.
///
/// `packjt77.f90:395` — `idbm=nint(idbm*10.0/3.0)` then a `0..60` range
/// check, which is the check that makes a random 5-bit field fail
/// rather than render.
fn wspr_dbm(raw: u32) -> Option<u32> {
    // `(20 * raw + 3) / 6` is `nint(raw * 10 / 3)` exactly, in integers:
    // a half-way case would need `2 * raw ≡ 3 (mod 6)`, whose left side
    // is even and right side odd, so there are none and any correct
    // rounding agrees. Integer because `f32::round` is `std`-only here
    // and this file compiles under `no_std` — which the feature matrix
    // caught and a `full`-only build would not have.
    let dbm = (20 * raw + 3) / 6;
    if dbm > 60 {
        return None;
    }
    Some(dbm)
}

/// The 16-bit add-on field of a WSPR type-2 message: a base-36 prefix
/// below `NZZZ`, a 1-3 character suffix above it.
///
/// Ported from `packjt77.f90:413-441`, including the `npfx > 12959`
/// rejection — the one branch there that sets `unpk77_success=.false.`
/// and returns.
fn wspr_prefix_suffix(npfx: u32, call: &str) -> Option<String> {
    const A2: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    const NZZZ: u32 = 46_656; // 36^3
    if npfx < NZZZ {
        let mut n = npfx;
        let mut cpfx = [b' '; 3];
        for i in (0..3).rev() {
            cpfx[i] = A2[(n % 36) as usize];
            n /= 36;
            if n == 0 {
                break;
            }
        }
        let pfx = core::str::from_utf8(&cpfx).ok()?.trim();
        return Some(cat(&[pfx, "/", call]));
    }
    let n = npfx - NZZZ;
    // At most three characters, so a fixed buffer rather than a `Vec`:
    // `vec!` is not in scope under `no_std` here, and nothing about a
    // 3-byte suffix wants the heap.
    let mut buf = [0u8; 3];
    let sfx: &[u8] = if n <= 35 {
        buf[0] = A2[n as usize];
        &buf[..1]
    } else if n <= 1295 {
        buf[0] = A2[(n / 36) as usize];
        buf[1] = A2[(n % 36) as usize];
        &buf[..2]
    } else if n <= 12_959 {
        buf[0] = A2[(n / 360) as usize];
        buf[1] = A2[((n / 10) % 36) as usize];
        buf[2] = A2[(n % 10) as usize];
        &buf[..3]
    } else {
        return None;
    };
    Some(cat(&[call, "/", core::str::from_utf8(sfx).ok()?]))
}

/// 6-character Maidenhead grid from the 25-bit field of a WSPR-type
/// (`i3=0, n3=6`) message.
///
/// Ported from `packjt77.f90`'s `to_grid`, bounds included: every digit
/// is range-checked, and `j5 == j6 == 24` is the sentinel for a
/// four-character grid, which upstream renders by leaving characters
/// 5-6 blank.
///
/// **Not** upstream's `to_grid6`, which is a different function on a
/// different base — see [`to_grid6`]. This was named `to_grid6` until
/// the type-5 port needed the real one and the collision surfaced.
fn to_grid(n: u32) -> Option<String> {
    let (g, len) = to_grid_bytes(n)?;
    Some(g[..len].iter().map(|&b| b as char).collect())
}

/// [`to_grid`]'s letters and their count (4 or 6): its checks without a `String`, for [`unpack77_ok`].
fn to_grid_bytes(n: u32) -> Option<([u8; 6], usize)> {
    let mut n = n;
    let j1 = n / (18 * 10 * 10 * 25 * 25);
    if j1 > 17 {
        return None;
    }
    n -= j1 * (18 * 10 * 10 * 25 * 25);
    let j2 = n / (10 * 10 * 25 * 25);
    if j2 > 17 {
        return None;
    }
    n -= j2 * (10 * 10 * 25 * 25);
    let j3 = n / (10 * 25 * 25);
    if j3 > 9 {
        return None;
    }
    n -= j3 * (10 * 25 * 25);
    let j4 = n / (25 * 25);
    if j4 > 9 {
        return None;
    }
    n -= j4 * (25 * 25);
    let j5 = n / 25;
    let j6 = n - j5 * 25;
    if j5 > 24 || j6 > 24 {
        return None;
    }
    let g = [
        b'A' + j1 as u8,
        b'A' + j2 as u8,
        b'0' + j3 as u8,
        b'0' + j4 as u8,
        b'A' + j5 as u8,
        b'A' + j6 as u8,
    ];
    Some((g, if j5 != 24 || j6 != 24 { 6 } else { 4 }))
}

/// Ported from `packjt77.f90`'s `to_grid6` — the strictly
/// six-character form used by the Type-5 (EU VHF contest) message.
///
/// Distinct from [`to_grid`] in both base and range: the subsquare
/// digits run `0..=23` (`A`..`X`) against a base of 24 rather than
/// `0..=24` against 25, and there is no four-character sentinel. The
/// consequence is a tight bound — `18*18*10*10*24*24 = 18_662_400`
/// valid codes in a 25-bit field, so 44 % of the field names no grid
/// at all and is refused, which `packjt77.f90:599` checks up front.
fn to_grid6(n: u32) -> Option<String> {
    Some(to_grid6_bytes(n)?.iter().map(|&b| b as char).collect())
}

/// [`to_grid6`]'s letters: its checks without a `String`, for [`unpack77_ok`].
fn to_grid6_bytes(n: u32) -> Option<[u8; 6]> {
    let mut n = n;
    let j1 = n / (18 * 10 * 10 * 24 * 24);
    if j1 > 17 {
        return None;
    }
    n -= j1 * (18 * 10 * 10 * 24 * 24);
    let j2 = n / (10 * 10 * 24 * 24);
    if j2 > 17 {
        return None;
    }
    n -= j2 * (10 * 10 * 24 * 24);
    let j3 = n / (10 * 24 * 24);
    if j3 > 9 {
        return None;
    }
    n -= j3 * (10 * 24 * 24);
    let j4 = n / (24 * 24);
    if j4 > 9 {
        return None;
    }
    n -= j4 * (24 * 24);
    let j5 = n / 24;
    let j6 = n - j5 * 24;
    if j5 > 23 || j6 > 23 {
        return None;
    }
    Some([
        b'A' + j1 as u8,
        b'A' + j2 as u8,
        b'0' + j3 as u8,
        b'0' + j4 as u8,
        b'A' + j5 as u8,
        b'A' + j6 as u8,
    ])
}

fn to_grid4(n: u32) -> Option<String> {
    Some(to_grid4_bytes(n)?.iter().map(|&b| b as char).collect())
}

/// [`to_grid4`]'s letters: its checks without a `String`, for [`unpack77_ok`].
fn to_grid4_bytes(n: u32) -> Option<[u8; 4]> {
    if n > MAX_GRID4 {
        return None;
    }
    let j1 = n / (18 * 10 * 10);
    let n = n % (18 * 10 * 10);
    let j2 = n / (10 * 10);
    let n = n % (10 * 10);
    let j3 = n / 10;
    let j4 = n % 10;
    if j1 > 17 || j2 > 17 {
        return None;
    }
    Some([
        b'A' + j1 as u8,
        b'A' + j2 as u8,
        b'0' + j3 as u8,
        b'0' + j4 as u8,
    ])
}

/// Decode a 71-bit free-text message (13 chars from a 42-char alphabet).
fn unpack_free_text(msg: &[u8]) -> String {
    let chars = free_text_bytes(msg);
    String::from_utf8(chars.to_vec())
        .unwrap_or_default()
        .trim()
        .to_string()
}

/// [`unpack_free_text`]'s 13 characters, untrimmed.
fn free_text_bytes(msg: &[u8]) -> [u8; 13] {
    let mut n = 0u128;
    for i in 0..71 {
        n = (n << 1) | (msg[i] & 1) as u128;
    }
    let mut chars = [b' '; 13];
    for i in (0..13).rev() {
        chars[i] = FREE_TEXT[(n % 42) as usize];
        n /= 42;
    }
    chars
}

// ── Public API ───────────────────────────────────────────────────────────────

/// Decode a 77-bit FT8 message into a human-readable string.
///
/// Returns `None` if the message type is unsupported or the bits are
/// inconsistent (e.g. unused type codes, bad grid index).
///
/// Supported types — every one `packjt77.f90` defines, since the
/// Type-5 port (issue #383); `0/2` and `i3 >= 6` are the codes
/// upstream itself marks unused and refuses.
/// - `0/0`  Free text
/// - `0/1`  DXpedition RR73
/// - `0/3`, `0/4`  ARRL Field Day: `CALL1 CALL2 [R] <ntx><class> SEC`
/// - `0/5`  Telemetry, 71 bits as 18 hex digits
/// - `0/6`  WSPR types 1/2/3
/// - `1`    Standard: `CALL1 CALL2 GRID` or `CALL1 CALL2 REPORT`
/// - `2`    Standard with `/P`
/// - `3`    ARRL RTTY Roundup
/// - `4`    One non-standard callsign + 12-bit hashed counterpart
/// - `5`    EU VHF contest: `<CALL> <CALL> [R] <rst><serial> GRID6`
pub fn unpack77(msg: &[u8]) -> Option<String> {
    // One implementation, not two. This used to carry a full copy of
    // the branch table that `unpack77_with_hash` also carries, the
    // two differing only in `unpack28` vs `unpack28_h` and the 10-bit
    // hash lookup — so every per-type validity check had to be written
    // twice or the two would disagree about what a valid message is.
    // An empty table makes `unpack28_h` identical to `unpack28` (its
    // only divergence is a `lookup22` hit, which an empty table cannot
    // produce), and `CallsignHashTable::new()` allocates nothing.
    unpack77_with_hash(msg, &CallsignHashTable::new())
}

/// Decode a 77-bit FT8 message, resolving hashed callsigns via a lookup table.
///
/// Behaves identically to [`unpack77`] but replaces `<...>` placeholders with
/// actual callsigns when they are found in the hash table.
/// Unpack, resolving hashed callsigns, **and register the callsigns
/// this message carries** so later messages can resolve *their*
/// hashes against them.
///
/// This is the flow WSJT-X runs: `save_hash_call` is invoked with the
/// callsign fields as they are unpacked, and the table it fills is
/// what turns a later `<...>` into a name. Without the registering
/// half a table stays empty and [`unpack77_with_hash`] can only ever
/// return placeholders — which is exactly what shipped until
/// 2026-09-20, when a CoreS3 on 7041 kHz rendered `<...>` in 69 of 380
/// decodes with no code anywhere in this crate or its consumers
/// calling [`CallsignHashTable::insert`] outside a test.
///
/// **Registration is by field, never by parsing the rendered text.**
/// A token scan cannot tell `PM95` from a callsign without duplicating
/// this walker's knowledge, and [`CallsignHashTable::insert`] rejects
/// only `CQ…` and strings under two characters — so `RRR`, `DX` and
/// `TU` would all be registered as callsigns. The failure that causes
/// is worse than a placeholder: a polluted entry resolves a later hash
/// to the *wrong* callsign, silently.
///
/// [`unpack77_with_hash`] keeps its shared borrow and stays
/// resolve-only, because `DecodeContext::callsign_hash_table` is an
/// `Arc<dyn Any + Send + Sync>` shared across the parallel decode path
/// and cannot hand out `&mut` without a mutex in a `no_std`,
/// `Send + Sync` context. Callers that own their table use this one.
pub fn unpack77_learn(msg: &[u8], ht: &mut CallsignHashTable) -> Option<String> {
    // Resolve first, learn second: a message must not be allowed to
    // resolve its own hash field against a call it is itself
    // introducing. WSJT-X has the same ordering for the same reason.
    let text = unpack77_with_hash(msg, ht);
    register_callsigns(msg, ht);
    text
}

/// Register the callsign fields of a 77-bit message into `ht`.
///
/// **Public because resolving and learning cannot always happen in the
/// same place.** The FT4 receiver runs `decode_candidate` on two cores
/// at once and its own comment names the reason it can: "no shared
/// mutable state". A `&mut` table there is not an option, so that
/// caller resolves with a shared borrow inside the workers and calls
/// this once per decode afterwards, single-threaded.
/// [`unpack77_learn`] is the convenience form for callers that have
/// no such constraint.
///
/// Walks the same `i3`/`n3` layout [`unpack77_with_hash`] does, but
/// only the callsign fields — the 28-bit standard-call tokens and, for
/// `i3 = 4`, the 58-bit nonstandard call, which is the field whose
/// hash other stations will be transmitting.
///
/// `unpack28` also yields `CQ`, `DE`, `QRZ`, `CQ DX` and `CQ 001` for
/// low tokens, so every candidate is filtered through
/// [`is_standard_callsign`]; the nonstandard call is registered as-is,
/// which is the whole point of it.
pub fn register_callsigns(msg: &[u8], ht: &mut CallsignHashTable) {
    if msg.len() != 77 {
        return;
    }
    let n3 = read_bits(msg, 71, 3);
    let i3 = read_bits(msg, 74, 3);

    let learn_std = |n28: u32, ht: &mut CallsignHashTable| {
        let Some(call) = unpack28(n28) else { return };
        if is_standard_callsign(&call) {
            ht.insert(&call);
        }
    };

    match i3 {
        0 => match n3 {
            // DXpedition and Field Day both carry two 28-bit calls at
            // the same offsets; free text (n3 = 0) carries none.
            1 | 3 | 4 => {
                learn_std(read_bits(msg, 0, 28), ht);
                learn_std(read_bits(msg, 28, 28), ht);
            }
            _ => {}
        },
        1 | 2 => {
            // The flag after each call is /R (type 1) or /P (type 2); upstream saves the call
            // with that suffix (rc1 `packjt77.f90:1755-1765`), and a later `<CALL/P>` hash names it.
            let suffix = if i3 == 1 { "/R" } else { "/P" };
            let learn_with_flag = |n28: u32, flag_at: usize, ht: &mut CallsignHashTable| {
                let Some(call) = unpack28(n28) else { return };
                if is_standard_callsign(&call) {
                    if read_bits(msg, flag_at, 1) == 1 {
                        ht.insert(&cat(&[&call, suffix]));
                    } else {
                        ht.insert(&call);
                    }
                }
            };
            learn_with_flag(read_bits(msg, 0, 28), 28, ht);
            learn_with_flag(read_bits(msg, 29, 28), 57, ht);
        }
        // ARRL RTTY Roundup: one bit of ITU flag first, so the fields
        // sit at 1 and 29 rather than 0 and 28.
        3 => {
            learn_std(read_bits(msg, 1, 28), ht);
            learn_std(read_bits(msg, 29, 28), ht);
        }
        // Nonstandard call. The 12-bit field is a *hash* of the other
        // station and carries no callsign to learn; the 58-bit field
        // is the call itself.
        4 => {
            let n58 = read_bits_u64(msg, 12, 58);
            let mut n = n58;
            let mut buf = [b' '; 11];
            for i in (0..11).rev() {
                let (q, r) = divmod38(n);
                buf[i] = C38[r as usize];
                n = q;
            }
            if let Ok(s) = core::str::from_utf8(&buf) {
                let call = s.trim();
                // Two characters is `insert`'s own floor; below it
                // there is nothing a hash could usefully name.
                if call.len() >= 2 {
                    ht.insert(call);
                }
            }
        }
        _ => {}
    }
}

pub fn unpack77_with_hash(msg: &[u8], ht: &CallsignHashTable) -> Option<String> {
    unpack77_fields(msg, ht).map(|m| m.render())
}

/// Whether one callsign *field* is plausible.
///
/// A field, not a token: [`Wsjt77Fields::callsigns`] yields exactly the
/// places a callsign can appear, so this never has to guess whether it
/// is looking at a grid or a report. Three things can legitimately be
/// there:
///
/// - a directed-CQ token (`CQ`, `DE`, `QRZ`, `CQ DX`, `CQ POTA`,
///   `CQ 123`) — `unpack28` renders the first three token codes and
///   the directed-CQ range as words;
/// - a hashed callsign, `<CALL>` or the unresolved `<...>`;
/// - an actual callsign, which goes to [`is_plausible_callsign`].
pub fn is_plausible_call(field: &str) -> bool {
    is_special_call_field(field) || is_plausible_callsign(field)
}

/// [`is_plausible_call`] of a [`Word`] (no whitespace at either end): the same verdict without the `trim`.
fn is_plausible_call_word(field: &str) -> bool {
    is_special_call_field(field) || is_valid_callsign_word(field)
}

/// The fields [`is_plausible_call`] takes without a callsign grammar: `CQ`, `DE`, `QRZ`, a directed CQ, a hash `<...>`.
fn is_special_call_field(field: &str) -> bool {
    matches!(field, "CQ" | "DE" | "QRZ")
        || field.starts_with("CQ ")
        || (field.starts_with('<') && field.ends_with('>'))
}

/// A decoded 77-bit message, **as fields** rather than as the string
/// they render to.
///
/// This is what [`unpack77_fields`] produces and what every later stage
/// consumes. The rendered form (its [`Display`](core::fmt::Display)) is for
/// humans, and asking a question of it means splitting it back into
/// tokens and guessing which ones were callsigns — the inverse of the
/// work `unpack77` just did, and wrong in ways that are invisible:
/// judging `JA1ABC 3Y0Z 6A EMA` by its tokens tests `6A` and `EMA`
/// against a callsign grammar, and judging `JA1ABC PM95 20` tests
/// `PM95` and `20`. Issue #383's filter did exactly that, and refused
/// three message types outright for as long as it existed.
///
/// Every field here was range-checked during unpacking — the ARRL
/// section index, the grid indices, the RTTY exchange — so the only
/// question left for a consumer is whether the *callsigns* are
/// plausible, which is what [`Wsjt77Fields::callsigns`] is for.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Wsjt77Fields {
    /// `i3=0, n3=0` — 13 characters from a 42-symbol alphabet. Nearly
    /// every bit pattern is one, so there is nothing here to check.
    FreeText(String),
    /// `i3=0, n3=1` — `CALL1 RR73; CALL2 <hash10> REPORT`.
    DxPedition {
        call1: String,
        call2: String,
        /// The 10-bit hash, rendered `<CALL>` or `<...>`.
        call3: String,
        report: String,
    },
    /// `i3=0, n3=3|4` — `CALL1 CALL2 [R] <ntx><class> SECTION`.
    FieldDay {
        call1: String,
        call2: String,
        ack: bool,
        transmitters: u32,
        class: char,
        section: &'static str,
    },
    /// `i3=0, n3=5` — 71 bits as 18 hex digits. Valid by
    /// construction, like [`Self::FreeText`].
    Telemetry(String),
    /// `i3=0, n3=6` — the WSPR types. `call` is a plain or hashed
    /// callsign; `tail` is the grid and power as rendered.
    Wspr { call: String, tail: String },
    /// `i3=1|2` — the standard message. `exchange` is the grid, the
    /// report, `RRR`/`RR73`/`73`, or empty for a bare `CQ CALL`.
    Standard {
        call1: String,
        call2: String,
        exchange: String,
    },
    /// `i3=3` — ARRL RTTY Roundup.
    RttyRoundup {
        thank_you: bool,
        call1: String,
        call2: String,
        ack: bool,
        rst: String,
        exchange: String,
    },
    /// `i3=4` — one non-standard callsign and one 12-bit hash, or a
    /// `CQ` from the non-standard one.
    Nonstandard {
        call1: String,
        call2: Option<String>,
        exchange: &'static str,
    },
    /// `i3=5` — EU VHF contest. **Both callsigns are hashes**, so the
    /// only evidence the message is real is that one of them resolved.
    EuVhfContest {
        call1: String,
        call2: String,
        ack: bool,
        exchange: String,
        grid6: String,
    },
}

/// The placeholder this module's hash resolvers emit when a
/// hash is not in the table.
pub const UNRESOLVED_HASH: &str = "<...>";

impl Wsjt77Fields {
    /// A standard (`i3` 1 / 2) or RTTY Roundup (`i3` 3) message's text as the pieces [`Display`](core::fmt::Display) writes, in
    /// order (`None` for the other kinds): what a check on the text can read without rendering it (`ft8b.f90`'s `/R` / `TU; `
    /// drop, `ft8::decode_block::process_candidates::wsjtx_quirky`), so `core::fmt` stays out of an image that renders nothing.
    pub(crate) fn standard_pieces(&self) -> Option<[&str; 9]> {
        match self {
            Self::Standard {
                call1,
                call2,
                exchange,
            } => Some([
                call1,
                " ",
                call2,
                if exchange.is_empty() { "" } else { " " },
                exchange,
                "",
                "",
                "",
                "",
            ]),
            Self::RttyRoundup {
                thank_you,
                call1,
                call2,
                ack,
                rst,
                exchange,
            } => Some([
                if *thank_you { "TU; " } else { "" },
                call1,
                " ",
                call2,
                " ",
                if *ack { "R " } else { "" },
                rst,
                " ",
                exchange,
            ]),
            _ => None,
        }
    }

    /// The callsign-bearing fields, in the order they render.
    ///
    /// Tokens like `CQ`, `CQ DX` and `<...>` come through as they are;
    /// [`is_plausible_call`] is what decides whether each is
    /// acceptable.
    pub fn callsigns(&self) -> impl Iterator<Item = &str> {
        let (a, b, c) = match self {
            Self::FreeText(_) | Self::Telemetry(_) => (None, None, None),
            Self::DxPedition {
                call1,
                call2,
                call3,
                ..
            } => (Some(&**call1), Some(&**call2), Some(&**call3)),
            Self::FieldDay { call1, call2, .. }
            | Self::Standard { call1, call2, .. }
            | Self::RttyRoundup { call1, call2, .. }
            | Self::EuVhfContest { call1, call2, .. } => (Some(&**call1), Some(&**call2), None),
            Self::Wspr { call, .. } => (Some(&**call), None, None),
            Self::Nonstandard { call1, call2, .. } => (Some(&**call1), call2.as_deref(), None),
        };
        [a, b, c].into_iter().flatten()
    }

    /// Whether this looks like a message someone sent, rather than a
    /// CRC survivor.
    ///
    /// The layers below are error *detection* — LDPC parity, then the
    /// CRC — and neither says anything about the message. A CRC-14
    /// false positive is a codeword the decoder converged on that is
    /// not the transmitted one, so its 77 bits are effectively
    /// uniform, and better than half of those unpack to a
    /// syntactically valid message.
    ///
    /// **This has no WSJT-X counterpart** — `ft8b.f90` accepts on
    /// `nbadcrc` and `nharderrors <= 36`. It exists because this
    /// crate's strategies *subtract* each decode from the audio before
    /// looking again, so a wrong one is not a cosmetic error: its
    /// waveform is removed from the residual and takes the real signal
    /// underneath with it. See
    /// `FrameDecodable::MESSAGE_FILTER_DEFAULT` for the measurement.
    pub fn is_plausible(&self) -> bool {
        match self {
            // Nothing to check — see the variant docs.
            Self::FreeText(_) | Self::Telemetry(_) => true,
            // Both callsigns are hashes; the message names neither
            // station unless one resolved, and an unresolved pair is
            // indistinguishable from a CRC survivor. 138 700 of every
            // 2 M uniform payloads reach this type
            // (`phantom_survival_rates`), so accepting it blind is a
            // 44 % rise in the surviving phantom population in
            // exchange for rows nobody can read.
            Self::EuVhfContest { call1, call2, .. } => {
                call1 != UNRESOLVED_HASH || call2 != UNRESOLVED_HASH
            }
            // The plain call of `i3=4` is `c58`: up to 11 characters, the
            // room WSJT-X made for callsigns the 28-bit form cannot hold —
            // special-event calls with long suffixes among them. `ft8b.f90`
            // accepts whatever `unpack77` renders there; this keeps the
            // structure check (prefix, number part, letters: `is_c58_special_call`)
            // and lifts only the 7-character / 4-letter-suffix limits of an
            // ordinary call; the number part may be a run of up to three digits
            // (`DM100ZM`, `LZ365BM`).
            // #721: `jt9` decodes `<...> DA0FONTANE` (BP, 15 hard errors) in
            // ft8_lib's `191111_110645.wav`; it was refused here for length.
            // Cost, `phantom_survival_rates` (2 M uniform payloads): `i3=4`
            // survivors 2 877 -> 11 153 of 250 135 (1.2 -> 4.5 %; WSJT-X keeps
            // all), every type together 644 220 -> 652 496 (+1.3 %); the digit
            // run then took them to 13 223 and 654 566 (+0.32 %).
            Self::Nonstandard { call1, call2, .. } => [Some(call1.as_str()), call2.as_deref()]
                .into_iter()
                .flatten()
                .all(|c| is_plausible_call(c) || is_c58_special_call(c)),
            _ => self.callsigns().all(is_plausible_call),
        }
    }
}

impl Wsjt77Fields {
    /// The message's text, as WSJT-X writes it: what [`Display`](core::fmt::Display) writes, built without `core::fmt`
    /// (what [`unpack77`] returns).
    pub fn render(&self) -> String {
        let r = |ack: bool| if ack { "R " } else { "" };
        match self {
            Self::FreeText(t) | Self::Telemetry(t) => t.clone(),
            Self::DxPedition {
                call1,
                call2,
                call3,
                report,
            } => cat(&[call1, " RR73; ", call2, " ", call3, " ", report]),
            Self::FieldDay {
                call1,
                call2,
                ack,
                transmitters,
                class,
                section,
            } => {
                let mut c = [0u8; 4];
                cat(&[
                    call1,
                    " ",
                    call2,
                    " ",
                    r(*ack),
                    &dec(*transmitters, 1),
                    class.encode_utf8(&mut c),
                    " ",
                    section,
                ])
            }
            Self::Wspr { call, tail } => cat(&[call, " ", tail]),
            Self::Standard { .. } | Self::RttyRoundup { .. } => {
                cat(&self.standard_pieces().unwrap_or_default())
            }
            Self::Nonstandard {
                call1,
                call2,
                exchange,
            } => match call2 {
                None => call1.clone(),
                Some(c2) if exchange.is_empty() => cat(&[call1, " ", c2]),
                Some(c2) => cat(&[call1, " ", c2, " ", exchange]),
            },
            Self::EuVhfContest {
                call1,
                call2,
                ack,
                exchange,
                grid6,
            } => cat(&[call1, " ", call2, " ", r(*ack), exchange, " ", grid6]),
        }
    }
}

impl core::fmt::Display for Wsjt77Fields {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(&self.render())
    }
}

/// Whether a decoded payload looks like a message someone sent.
///
/// Decodes once with [`unpack77_fields`] and asks
/// [`Wsjt77Fields::is_plausible`]. There is no text stage: nothing
/// here renders a message and splits it back into tokens.
pub fn is_plausible_payload(msg: &[u8]) -> bool {
    is_plausible_payload_with_hash(msg, &CallsignHashTable::new())
}

/// [`is_plausible_payload`] with the caller's hashed-callsign table.
///
/// It matters for exactly one type. The EU VHF contest message
/// (`i3=5`) carries **two hashes and no plain callsign**, so the only
/// evidence it is real is that one of them resolves — and against an
/// empty table none can, which refuses the type outright.
///
/// **No decode path supplies a table here yet**, so that is the
/// shipped behaviour: `i3=5` is refused wherever the verdict is
/// applied. That is deliberate rather than overlooked — an unresolved
/// `<...> <...> R 590003 IO91NP` names neither station, so it is not a
/// message an operator can act on. Threading the table that
/// [`unpack77_with_hash`] already takes down to this point is the fix,
/// and it is a change to the request API rather than to this function.
pub fn is_plausible_payload_with_hash(msg: &[u8], ht: &CallsignHashTable) -> bool {
    unpack77_fields(msg, ht).is_some_and(|m| m.is_plausible())
}

/// The one decode: bits to fields. `unpack77`/`unpack77_with_hash`
/// render the result; `Wsjt77Fields::is_plausible` judges it. Nothing
/// downstream re-parses the rendered string.
pub fn unpack77_fields(msg: &[u8], ht: &CallsignHashTable) -> Option<Wsjt77Fields> {
    let n3 = read_bits(msg, 71, 3);
    let i3 = read_bits(msg, 74, 3);
    let decoded = unpack77_dispatch(msg, ht, i3, n3)?;
    // `packjt77.f90:616` — the last thing upstream's `unpack77` does,
    // for every type: `if(msg(1:4).eq.'CQ <') unpk77_success=.false.`
    // A CQ is addressed to nobody, so the station it names cannot be a
    // hash: nothing can have introduced one. Upstream tests the
    // assembled string's first four characters; the fields say the
    // same thing without the substring.
    let refuse = {
        let mut calls = decoded.callsigns();
        matches!((calls.next(), calls.next()), (Some(a), Some(b))
            if (a == "CQ" || a.starts_with("CQ ")) && b.starts_with('<'))
    };
    if refuse {
        return None;
    }
    Some(decoded)
}

/// `(n / 38, n % 38)` by long division in 16-bit steps on `u32`: on a 32-bit target `n / 38` on a `u64` links
/// `__aeabi_uldivmod` and its 64-bit division (620 bytes of the armv7a FT8 image, 664 of FT4's, `docs/notes/ICAP_FIT.md`), for this loop alone.
/// Each step divides `r * 2^16 + digit` with `r < 38`, which fits a `u32`. Held to `u64`'s `/` and `%` by
/// `divmod38_is_u64_division`.
fn divmod38(n: u64) -> (u64, u32) {
    let mut q = 0u64;
    let mut r = 0u32;
    for s in [48u32, 32, 16, 0] {
        let cur = (r << 16) | ((n >> s) as u32 & 0xffff);
        q |= u64::from(cur / 38) << s;
        r = cur % 38;
    }
    (q, r)
}

/// The 11 characters of type 4's 58-bit call (`packjt77.f90:568-571`), untrimmed.
fn nonstd_bytes(n58: u64) -> [u8; 11] {
    let mut n = n58;
    let mut buf = [b' '; 11];
    for i in (0..11).rev() {
        let (q, r) = divmod38(n);
        buf[i] = C38[r as usize];
        n = q;
    }
    buf
}

/// `unpack77_fields(msg, &CallsignHashTable::new()).is_some()`, rendering nothing: upstream's `unpk77_success` for a decoder
/// with no hash table, which is what `ft4_decode.f90:447-448` drops a decode on. A decoder that only needs the verdict links
/// this and not the text (`docs/notes/ICAP_FIT.md`). It reads the fields through the same helpers [`unpack77_fields`] does
/// ([`unpack28_word`], the grid and free-text letters); each `return false` below is a `None` (or the final CQ refusal) there,
/// named by the line it mirrors. Kept apart from [`unpack77_lite`], which carries the calls' text, because FT4 reads only
/// the verdict: built on the lite form FT4's image was 4.6 KB larger (`docs/notes/ICAP_FIT.md`). Test `lite_is_unpack77_fields`.
// read only by `ft4::cells`, which is built under exactly this
#[cfg_attr(
    not(all(
        feature = "cells-flow",
        feature = "ft4",
        feature = "ft8",
        any(feature = "fft-rustfft", feature = "fft-extern")
    )),
    allow(dead_code)
)]
pub(crate) fn unpack77_ok(msg: &[u8]) -> bool {
    let n3 = read_bits(msg, 71, 3);
    let i3 = read_bits(msg, 74, 3);
    // the call of a field with no table: `None` where `unpack28_h` is `None`, else whether it is a CQ and whether a hash
    let call = |n28: u32| -> Option<(bool, bool)> {
        if n28 >= NTOKENS && n28 - NTOKENS < MAX22 {
            return Some((false, true));
        }
        let w = unpack28_word(n28)?;
        Some((w.is_cq(), w.as_str().starts_with('<')))
    };
    // `packjt77.f90:616`: a CQ whose second call is a hash
    let refused = |a: (bool, bool), b: (bool, bool)| a.0 && b.1;
    match i3 {
        0 => match n3 {
            0 => free_text_bytes(msg).iter().any(|&c| c != b' '),
            1 | 3 | 4 => {
                let (n28a, n28b) = (read_bits(msg, 0, 28), read_bits(msg, 28, 28));
                if n28a <= 2 || n28b <= 2 {
                    return false;
                }
                if n3 != 1 {
                    let isec = read_bits(msg, 64, 7) as usize;
                    if isec < 1 || isec > ARRL_SECTIONS.len() {
                        return false;
                    }
                }
                match (call(n28a), call(n28b)) {
                    (Some(a), Some(b)) => !refused(a, b),
                    _ => false,
                }
            }
            5 => true,
            6 => {
                let (j48, j49, j50) = (msg[47] & 1, msg[48] & 1, msg[49] & 1);
                if j50 == 1 {
                    let npfx = read_bits(msg, 28, 16);
                    wspr_dbm(read_bits(msg, 44, 5)).is_some()
                        && call(read_bits(msg, 0, 28)).is_some()
                        && (npfx < 46_656 || npfx - 46_656 <= 12_959)
                } else if j49 == 0 {
                    wspr_dbm(read_bits(msg, 43, 5)).is_some()
                        && to_grid4_bytes(read_bits(msg, 28, 15)).is_some()
                        && call(read_bits(msg, 0, 28)).is_some()
                } else if j48 == 0 {
                    // the call is a 22-bit hash: `unpack28_h` cannot refuse it
                    to_grid_bytes(read_bits(msg, 22, 25)).is_some()
                } else {
                    false
                }
            }
            _ => false,
        },
        1 | 2 => {
            let (Some(a), Some(b)) = (call(read_bits(msg, 0, 28)), call(read_bits(msg, 29, 28)))
            else {
                return false;
            };
            let ir = msg[58] & 1;
            let igrid = read_bits(msg, 59, 15);
            let ok = if igrid <= MAX_GRID4 {
                !(a.0 && ir == 1) && to_grid4_bytes(igrid).is_some()
            } else {
                !(a.0 && igrid - MAX_GRID4 >= 2)
            };
            ok && !refused(a, b)
        }
        3 => {
            let (Some(a), Some(b)) = (call(read_bits(msg, 1, 28)), call(read_bits(msg, 29, 28)))
            else {
                return false;
            };
            let nexch = read_bits(msg, 61, 13) as usize;
            let exch =
                (nexch > 8000 && nexch - 8000 <= RTTY_STATES.len()) || (1..=7999).contains(&nexch);
            exch && !refused(a, b)
        }
        // both calls are hashes: never a CQ
        5 => to_grid6_bytes(read_bits(msg, 49, 25)).is_some(),
        4 => {
            // `nrpt` is two bits, so all four exchanges exist; a flipped pair puts the 58-bit call first, and the hash second
            let (iflip, icq) = (msg[70] & 1, msg[73] & 1);
            if icq == 1 || iflip == 0 {
                return true;
            }
            let buf = nonstd_bytes(read_bits_u64(msg, 12, 58));
            let mut w = Word::new();
            w.push_trimmed(&buf);
            !w.is_cq()
        }
        _ => false,
    }
}

/// What a decoder's checks read of a message, kept on the stack: [`unpack77_fields`] with no hash table, the calls and the
/// standard / RTTY pieces in [`Word`]s rather than `String`s, so an image whose decoder renders nothing links no text
/// building (`docs/notes/ICAP_FIT.md`). Made by [`unpack77_lite`], which is [`unpack77_dispatch`] line for line; the verdicts
/// read through the same `&str` checks [`Wsjt77Fields`] uses. Test `lite_is_unpack77_fields`: the same `None`s, calls,
/// pieces and [`Wsjt77Fields::is_plausible`] on every payload sampled.
#[cfg_attr(
    not(all(feature = "ft8", any(feature = "fft-rustfft", feature = "fft-extern"))),
    allow(dead_code)
)]
#[derive(Clone, Copy)]
pub(crate) struct Fields77Lite {
    kind: LiteKind,
    calls: [Word; 3],
    ncalls: u8,
    // the standard / RTTY pieces past the calls (`standard_pieces`)
    tu: bool,
    ack: bool,
    rst: Word,
    exch: Word,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum LiteKind {
    /// free text and telemetry: no calls, nothing to check
    NoCalls,
    Standard,
    Rtty,
    Nonstandard,
    EuVhf,
    /// DXpedition, Field Day, WSPR: calls and nothing else read
    Other,
}

#[cfg_attr(
    not(all(feature = "ft8", any(feature = "fft-rustfft", feature = "fft-extern"))),
    allow(dead_code)
)]
impl Fields77Lite {
    fn new(kind: LiteKind, calls: &[Word]) -> Self {
        let mut c = [Word::new(); 3];
        c[..calls.len()].copy_from_slice(calls);
        Fields77Lite {
            kind,
            calls: c,
            ncalls: calls.len() as u8,
            tu: false,
            ack: false,
            rst: Word::new(),
            exch: Word::new(),
        }
    }

    /// [`Wsjt77Fields::callsigns`].
    pub(crate) fn callsigns(&self) -> impl Iterator<Item = &str> {
        self.calls[..self.ncalls as usize].iter().map(Word::as_str)
    }

    /// [`Wsjt77Fields::standard_pieces`].
    pub(crate) fn standard_pieces(&self) -> Option<[&str; 9]> {
        let c = |i: usize| self.calls[i].as_str();
        match self.kind {
            LiteKind::Standard => {
                let exchange = self.exch.as_str();
                Some([
                    c(0),
                    " ",
                    c(1),
                    if exchange.is_empty() { "" } else { " " },
                    exchange,
                    "",
                    "",
                    "",
                    "",
                ])
            }
            LiteKind::Rtty => Some([
                if self.tu { "TU; " } else { "" },
                c(0),
                " ",
                c(1),
                " ",
                if self.ack { "R " } else { "" },
                self.rst.as_str(),
                " ",
                self.exch.as_str(),
            ]),
            _ => None,
        }
    }

    /// [`Wsjt77Fields::is_plausible`].
    pub(crate) fn is_plausible(&self) -> bool {
        match self.kind {
            LiteKind::NoCalls => true,
            LiteKind::EuVhf => {
                self.calls[0].as_str() != UNRESOLVED_HASH
                    || self.calls[1].as_str() != UNRESOLVED_HASH
            }
            LiteKind::Nonstandard => self
                .callsigns()
                .all(|c| is_plausible_call_word(c) || is_c58_special_call(c)),
            _ => self.callsigns().all(is_plausible_call_word),
        }
    }
}

impl Word {
    fn of(bytes: &[u8]) -> Self {
        let mut w = Word::new();
        w.push(bytes);
        w
    }

    /// [`push_dec`].
    fn push_dec(&mut self, mut v: u32, width: usize) {
        let (mut d, mut n) = ([0u8; 10], 0);
        loop {
            d[n] = b'0' + (v % 10) as u8;
            n += 1;
            v /= 10;
            if v == 0 {
                break;
            }
        }
        for _ in n..width {
            self.push(b"0");
        }
        for i in (0..n).rev() {
            self.push(&[d[i]]);
        }
    }
}

/// `unpack28_h(n28, &CallsignHashTable::new())`: a hash renders `<...>`.
fn call28_word(n28: u32) -> Option<Word> {
    if n28 >= NTOKENS && n28 - NTOKENS < MAX22 {
        return Some(Word::of(UNRESOLVED_HASH.as_bytes()));
    }
    unpack28_word(n28)
}

/// [`unpack77_fields`] with no hash table, into a [`Fields77Lite`]: each arm is the same arm of [`unpack77_dispatch`], and
/// the CQ-to-a-hash refusal after it (`packjt77.f90:616`).
// read by `ft4::cells` and FT8's `decode_block`
#[cfg_attr(
    not(all(feature = "ft8", any(feature = "fft-rustfft", feature = "fft-extern"))),
    allow(dead_code)
)]
pub(crate) fn unpack77_lite(msg: &[u8]) -> Option<Fields77Lite> {
    let n3 = read_bits(msg, 71, 3);
    let i3 = read_bits(msg, 74, 3);
    let hash = || Word::of(UNRESOLVED_HASH.as_bytes());
    let lite = match i3 {
        0 => match n3 {
            0 => {
                if free_text_bytes(msg).iter().all(|&c| c == b' ') {
                    return None;
                }
                Fields77Lite::new(LiteKind::NoCalls, &[])
            }
            5 => Fields77Lite::new(LiteKind::NoCalls, &[]),
            1 => {
                let (n28a, n28b) = (read_bits(msg, 0, 28), read_bits(msg, 28, 28));
                if n28a <= 2 || n28b <= 2 {
                    return None;
                }
                let (c1, c2) = (call28_word(n28a)?, call28_word(n28b)?);
                Fields77Lite::new(LiteKind::Other, &[c1, c2, hash()])
            }
            6 => {
                let (j48, j49, j50) = (msg[47] & 1, msg[48] & 1, msg[49] & 1);
                let call = if j50 == 1 {
                    let npfx = read_bits(msg, 28, 16);
                    wspr_dbm(read_bits(msg, 44, 5))?;
                    let call = call28_word(read_bits(msg, 0, 28))?;
                    wspr_prefix_suffix_word(npfx, call)?
                } else if j49 == 0 {
                    wspr_dbm(read_bits(msg, 43, 5))?;
                    to_grid4_bytes(read_bits(msg, 28, 15))?;
                    call28_word(read_bits(msg, 0, 28))?
                } else if j48 == 0 {
                    to_grid_bytes(read_bits(msg, 22, 25))?;
                    hash()
                } else {
                    return None;
                };
                Fields77Lite::new(LiteKind::Other, &[call])
            }
            3 | 4 => {
                let (n28a, n28b) = (read_bits(msg, 0, 28), read_bits(msg, 28, 28));
                if n28a <= 2 || n28b <= 2 {
                    return None;
                }
                let isec = read_bits(msg, 64, 7) as usize;
                if isec < 1 || isec > ARRL_SECTIONS.len() {
                    return None;
                }
                let (c1, c2) = (call28_word(n28a)?, call28_word(n28b)?);
                Fields77Lite::new(LiteKind::Other, &[c1, c2])
            }
            _ => return None,
        },
        1 | 2 => {
            let n28a = read_bits(msg, 0, 28);
            let ipa = msg[28] & 1;
            let n28b = read_bits(msg, 29, 28);
            let ipb = msg[57] & 1;
            let ir = msg[58] & 1;
            let igrid = read_bits(msg, 59, 15);
            let mut c1 = call28_word(n28a)?;
            let mut c2 = call28_word(n28b)?;
            let sfx: &[u8] = if i3 == 1 { b"/R" } else { b"/P" };
            if ipa == 1 && !c1.as_str().starts_with('<') && !c1.as_str().starts_with("CQ") {
                c1.push(sfx);
            }
            if ipb == 1 && !c2.as_str().starts_with('<') {
                c2.push(sfx);
            }
            let is_cq = c1.is_cq();
            let mut exch = Word::new();
            if igrid <= MAX_GRID4 {
                if is_cq && ir == 1 {
                    return None;
                }
                let grid = to_grid4_bytes(igrid)?;
                if ir == 1 {
                    exch.push(b"R ");
                }
                exch.push(&grid);
            } else {
                let irpt = igrid - MAX_GRID4;
                if is_cq && irpt >= 2 {
                    return None;
                }
                match irpt {
                    1 => {}
                    2 => exch.push(b"RRR"),
                    3 => exch.push(b"RR73"),
                    4 => exch.push(b"73"),
                    n => {
                        // `fmt_report`
                        let mut isnr = n as i32 - 35;
                        if isnr > 50 {
                            isnr -= 101;
                        }
                        if ir == 1 {
                            exch.push(b"R");
                        }
                        exch.push(if isnr >= 0 { b"+" } else { b"-" });
                        exch.push_dec(isnr.unsigned_abs(), 2);
                    }
                }
            }
            let mut l = Fields77Lite::new(LiteKind::Standard, &[c1, c2]);
            l.exch = exch;
            l
        }
        3 => {
            let itu = msg[0] & 1;
            let n28a = read_bits(msg, 1, 28);
            let n28b = read_bits(msg, 29, 28);
            let ir = msg[57] & 1;
            let irpt = read_bits(msg, 58, 3);
            let nexch = read_bits(msg, 61, 13);
            let (c1, c2) = (call28_word(n28a)?, call28_word(n28b)?);
            let mut rst = Word::of(b"5");
            rst.push_dec(irpt + 2, 1);
            rst.push(b"9");
            let mut exch = Word::new();
            if nexch > 8000 && (nexch as usize - 8000) <= RTTY_STATES.len() {
                exch.push(RTTY_STATES[(nexch as usize - 8000) - 1].as_bytes());
            } else if (1..=7999).contains(&nexch) {
                exch.push_dec(nexch, 4);
            } else {
                return None;
            }
            let mut l = Fields77Lite::new(LiteKind::Rtty, &[c1, c2]);
            (l.tu, l.ack, l.rst, l.exch) = (itu == 1, ir == 1, rst, exch);
            l
        }
        5 => {
            to_grid6_bytes(read_bits(msg, 49, 25))?;
            Fields77Lite::new(LiteKind::EuVhf, &[hash(), hash()])
        }
        4 => {
            let iflip = msg[70] & 1;
            let icq = msg[73] & 1;
            let mut nonstd = Word::new();
            nonstd.push_trimmed(&nonstd_bytes(read_bits_u64(msg, 12, 58)));
            if icq == 1 {
                Fields77Lite::new(LiteKind::Nonstandard, &[Word::of(b"CQ"), nonstd])
            } else if iflip == 0 {
                Fields77Lite::new(LiteKind::Nonstandard, &[hash(), nonstd])
            } else {
                Fields77Lite::new(LiteKind::Nonstandard, &[nonstd, hash()])
            }
        }
        _ => return None,
    };
    // `packjt77.f90:616`
    let mut calls = lite.callsigns();
    let refuse = matches!((calls.next(), calls.next()), (Some(a), Some(b))
        if (a == "CQ" || a.starts_with("CQ ")) && b.starts_with('<'));
    (!refuse).then_some(lite)
}

/// [`wspr_prefix_suffix`] into a [`Word`].
fn wspr_prefix_suffix_word(npfx: u32, call: Word) -> Option<Word> {
    const A2: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
    const NZZZ: u32 = 46_656;
    let mut w = Word::new();
    if npfx < NZZZ {
        let mut n = npfx;
        let mut cpfx = [b' '; 3];
        for i in (0..3).rev() {
            cpfx[i] = A2[(n % 36) as usize];
            n /= 36;
            if n == 0 {
                break;
            }
        }
        w.push_trimmed(&cpfx);
        w.push(b"/");
        w.push(call.as_str().as_bytes());
        return Some(w);
    }
    let n = npfx - NZZZ;
    w.push(call.as_str().as_bytes());
    w.push(b"/");
    if n <= 35 {
        w.push(&[A2[n as usize]]);
    } else if n <= 1295 {
        w.push(&[A2[(n / 36) as usize], A2[(n % 36) as usize]]);
    } else if n <= 12_959 {
        w.push(&[
            A2[(n / 360) as usize],
            A2[((n / 10) % 36) as usize],
            A2[(n % 10) as usize],
        ]);
    } else {
        return None;
    }
    Some(w)
}

fn unpack77_dispatch(msg: &[u8], ht: &CallsignHashTable, i3: u32, n3: u32) -> Option<Wsjt77Fields> {
    match i3 {
        0 => match n3 {
            0 => {
                let text = unpack_free_text(msg);
                if text.is_empty() {
                    None
                } else {
                    Some(Wsjt77Fields::FreeText(text))
                }
            }
            1 => {
                // DXpedition: CALL1 RR73; CALL2 <hash10> REPORT
                let n28a = read_bits(msg, 0, 28);
                let n28b = read_bits(msg, 28, 28);
                let n10 = read_bits(msg, 56, 10);
                let n5 = read_bits(msg, 66, 5);
                let irpt = 2 * n5 as i32 - 30;
                let crpt = signed2(irpt);
                // `packjt77.f90:318,320` — both callsign fields are
                // checked against the token range. `n28 <= 2` is
                // `DE` / `QRZ` / `CQ`, which `unpack28` renders as a
                // word: a DXpedition participant cannot be one, so a
                // field that lands there is a CRC-14 survivor rather
                // than a message.
                if n28a <= 2 || n28b <= 2 {
                    return None;
                }
                let c1 = unpack28_h(n28a, ht)?;
                let c2 = unpack28_h(n28b, ht)?;
                let c3 = if let Some(call) = ht.lookup10(n10) {
                    bracketed(call)
                } else {
                    "<...>".to_string()
                };
                Some(Wsjt77Fields::DxPedition {
                    call1: c1,
                    call2: c2,
                    call3: c3,
                    report: crpt,
                })
            }
            5 => {
                // `packjt77.f90:1632-1640` (rc1): three fields written with
                // `format(3z6.6)`, so always 18 hex digits, leading zeros
                // kept (an older version blanked them; rc1 does not).
                let mut hex = String::with_capacity(18);
                push_hex(&mut hex, read_bits(msg, 0, 23), 6);
                push_hex(&mut hex, read_bits(msg, 23, 24), 6);
                push_hex(&mut hex, read_bits(msg, 47, 24), 6);
                Some(Wsjt77Fields::Telemetry(hex))
            }
            6 => {
                // `packjt77.f90:372` — WSPR-type. `itype` comes from bits
                // 48..50 (1-based in Fortran), i.e. `msg[47..50]` here.
                let (j48, j49, j50) = (msg[47] & 1, msg[48] & 1, msg[49] & 1);
                let itype = if j50 == 1 {
                    2
                } else if j49 == 0 {
                    1
                } else if j48 == 0 {
                    3
                } else {
                    return None;
                };
                match itype {
                    1 => {
                        let n28 = read_bits(msg, 0, 28);
                        let igrid4 = read_bits(msg, 28, 15);
                        let idbm = wspr_dbm(read_bits(msg, 43, 5))?;
                        let grid = to_grid4(igrid4)?;
                        Some(Wsjt77Fields::Wspr {
                            call: unpack28_h(n28, ht)?,
                            tail: cat(&[&grid, " ", &dec(idbm, 1)]),
                        })
                    }
                    2 => {
                        let n28 = read_bits(msg, 0, 28);
                        let npfx = read_bits(msg, 28, 16);
                        let idbm = wspr_dbm(read_bits(msg, 44, 5))?;
                        let call = unpack28_h(n28, ht)?;
                        let composed = wspr_prefix_suffix(npfx, &call)?;
                        Some(Wsjt77Fields::Wspr {
                            call: composed,
                            tail: dec(idbm, 1),
                        })
                    }
                    _ => {
                        let n22 = read_bits(msg, 0, 22);
                        let igrid6 = read_bits(msg, 22, 25);
                        let grid = to_grid(igrid6)?;
                        Some(Wsjt77Fields::Wspr {
                            call: unpack28_h(n22 + NTOKENS, ht)?,
                            tail: grid,
                        })
                    }
                }
            }
            3 | 4 => {
                // `packjt77.f90:333-357` — ARRL Field Day, laid out
                // `2b28,b1,b4,b3,b7` (`:337`) over the 71 payload bits:
                // two callsigns, the `R` flag, the transmitter count,
                // the class letter and the ARRL section.
                let (n28a, n28b) = (read_bits(msg, 0, 28), read_bits(msg, 28, 28));
                // `packjt77.f90:343,345` — the same token-range check
                // upstream applies to Field Day's two callsign fields.
                if n28a <= 2 || n28b <= 2 {
                    return None;
                }
                let ir = msg[56] & 1;
                let intx = read_bits(msg, 57, 4);
                let nclass = read_bits(msg, 61, 3);
                let isec = read_bits(msg, 64, 7) as usize;
                // `packjt77.f90:338` — `isec` is a 1-based index into an
                // 86-entry table carried in a 7-bit field, so 42 of its
                // 128 codes name no section at all. Upstream refuses the
                // message; this was the last unported check of the four
                // the type carries, and it is the largest single filter
                // in the family (see `phantom_survival_rates`).
                if isec < 1 || isec > ARRL_SECTIONS.len() {
                    return None;
                }
                let sec = ARRL_SECTIONS[isec - 1];
                // `packjt77.f90:346-347`: the count is 1-based, and
                // n3=4 is simply the +16 continuation of n3=3's range.
                let ntx = intx + 1 + if n3 == 4 { 16 } else { 0 };
                let class = (b'A' + nclass as u8) as char;
                let c1 = unpack28_h(n28a, ht)?;
                let c2 = unpack28_h(n28b, ht)?;
                // `packjt77.f90:350-357` writes this as four separate
                // cases because its `cntx` is a fixed-width `character*3`
                // whose leading blank doubles as the separator for
                // `ntx < 10`. Formatting the number directly makes all
                // four collapse into one, with identical output.
                Some(Wsjt77Fields::FieldDay {
                    call1: c1,
                    call2: c2,
                    ack: ir == 1,
                    transmitters: ntx,
                    class,
                    section: sec,
                })
            }
            _ => None,
        },

        1 | 2 => {
            let n28a = read_bits(msg, 0, 28);
            let ipa = msg[28] & 1;
            let n28b = read_bits(msg, 29, 28);
            let ipb = msg[57] & 1;
            let ir = msg[58] & 1;
            let igrid = read_bits(msg, 59, 15);

            let mut c1 = unpack28_h(n28a, ht)?;
            let mut c2 = unpack28_h(n28b, ht)?;

            if ipa == 1 && !c1.starts_with('<') && !c1.starts_with("CQ") {
                c1.push_str(if i3 == 1 { "/R" } else { "/P" });
            }
            if ipb == 1 && !c2.starts_with('<') {
                c2.push_str(if i3 == 1 { "/R" } else { "/P" });
            }

            // `packjt77.f90:494,509` — a CQ is a call to no one in
            // particular, so it cannot acknowledge (`R`) and it cannot
            // carry a report. Upstream tests the assembled message's
            // first three characters; `c1` is what those come from, and
            // every CQ token `unpack28` produces (`CQ`, `CQ 123`,
            // `CQ DX`) starts the message with `CQ `.
            let is_cq = c1 == "CQ" || c1.starts_with("CQ ");
            let report = if igrid <= MAX_GRID4 {
                if is_cq && ir == 1 {
                    return None;
                }
                let grid = to_grid4(igrid)?;
                if ir == 0 { grid } else { cat(&["R ", &grid]) }
            } else {
                let irpt = igrid - MAX_GRID4;
                // `irpt == 1` is the bare `CQ CALL` form and is the only
                // one a CQ may take; 2..4 are RRR / RR73 / 73 and 5+ is
                // a signal report.
                if is_cq && irpt >= 2 {
                    return None;
                }
                match irpt {
                    1 => String::new(),
                    2 => "RRR".to_string(),
                    3 => "RR73".to_string(),
                    4 => "73".to_string(),
                    n => {
                        let mut isnr = n as i32 - 35;
                        if isnr > 50 {
                            isnr -= 101;
                        }
                        fmt_report(isnr, ir)
                    }
                }
            };

            Some(Wsjt77Fields::Standard {
                call1: c1,
                call2: c2,
                exchange: report,
            })
        }

        3 => {
            // Hashed-callsign variant of the ARRL RTTY Roundup unpack;
            // see `unpack77` for the bit-layout commentary.
            let itu = msg[0] & 1;
            let n28a = read_bits(msg, 1, 28);
            let n28b = read_bits(msg, 29, 28);
            let ir = msg[57] & 1;
            let irpt = read_bits(msg, 58, 3) as u8;
            let nexch = read_bits(msg, 61, 13);
            let c1 = unpack28_h(n28a, ht)?;
            let c2 = unpack28_h(n28b, ht)?;
            let rst = cat(&["5", &dec(u32::from(irpt) + 2, 1), "9"]);
            let exch = if nexch > 8000 && (nexch as usize - 8000) <= RTTY_STATES.len() {
                RTTY_STATES[(nexch as usize - 8000) - 1].to_string()
            } else if (1..=7999).contains(&nexch) {
                dec(nexch, 4)
            } else {
                // `packjt77.f90:532-551` builds `msg` only inside the
                // `imult` / `nserial` range arms, so an exchange
                // outside both leaves it blank — upstream still reports
                // success and prints an empty line. **Deliberate
                // divergence**: refuse instead. `pack77_3` cannot
                // produce such a value, so the only thing that reaches
                // here is a CRC survivor, and the `[RTTY]` marker this
                // used to return made the verdict of the day — then a
                // text rule — short-circuit past the callsign check.
                // Those 22 of 8192 exchange codes were the entire
                // surviving i3=3 phantom population
                // (`phantom_survival_rates`).
                return None;
            };
            Some(Wsjt77Fields::RttyRoundup {
                thank_you: itu == 1,
                call1: c1,
                call2: c2,
                ack: ir == 1,
                rst,
                exchange: exch,
            })
        }

        5 => {
            // `packjt77.f90:593-610` — EU VHF contest, laid out
            // `b12,b22,b1,b3,b11,b25` over the 74 payload bits: two
            // *always-hashed* callsigns (`pack77_5` refuses the type
            // unless both are written `<CALL>`), the `R` flag, the
            // RS(T) report, a serial and a six-character grid.
            //
            // Unimplemented until now — the outer `match` fell through
            // to `_ => None`, so an EU VHF contest frame was a dropped
            // decode rather than a rejected one, the same gap the
            // telemetry and WSPR types had.
            let n12 = read_bits(msg, 0, 12);
            let n22 = read_bits(msg, 12, 22);
            let ir = msg[34] & 1;
            let irpt = read_bits(msg, 35, 3);
            let iserial = read_bits(msg, 38, 11);
            let igrid6 = read_bits(msg, 49, 25);
            // `packjt77.f90:599` guards this before unpacking anything
            // else; [`to_grid6`]'s own bounds are the same test, so
            // running it first is equivalent and keeps one copy.
            let grid = to_grid6(igrid6)?;
            let c1 = resolve_hash12(n12, ht);
            let c2 = resolve_hash22(n22, ht);
            // `packjt77.f90:607` — `write(cexch,'(i2,i4.4)') nrs,iserial`.
            let nrs = 52 + irpt;
            Some(Wsjt77Fields::EuVhfContest {
                call1: c1,
                call2: c2,
                ack: ir == 1,
                exchange: cat(&[&dec(nrs, 2), &dec(iserial, 4)]),
                grid6: grid,
            })
        }

        4 => {
            let n12 = read_bits(msg, 0, 12);
            let n58 = read_bits_u64(msg, 12, 58);
            let iflip = msg[70] & 1;
            let nrpt = read_bits(msg, 71, 2);
            let icq = msg[73] & 1;

            let buf = nonstd_bytes(n58);
            let nonstd = String::from_utf8(buf.to_vec())
                .unwrap_or_default()
                .trim()
                .to_string();

            if icq == 1 {
                return Some(Wsjt77Fields::Nonstandard {
                    call1: "CQ".to_string(),
                    call2: Some(nonstd),
                    exchange: "",
                });
            }

            let hashed = resolve_hash12(n12, ht);
            let (c1, c2) = if iflip == 0 {
                (hashed, nonstd)
            } else {
                (nonstd, hashed)
            };

            let exchange = match nrpt {
                0 => "",
                1 => "RRR",
                2 => "RR73",
                3 => "73",
                _ => return None,
            };
            Some(Wsjt77Fields::Nonstandard {
                call1: c1,
                call2: Some(c2),
                exchange,
            })
        }

        _ => None,
    }
}

// ── Callsign validation ─────────────────────────────────────────────────────

/// Check if a callsign matches the standard amateur radio format.
///
/// Based on WSJT-X `MainWindow::stdCall` regex:
/// ```text
/// (part1)(part2)(/R|/P)?
/// part1: [A-Z]{0,2} | [A-Z][0-9] | [0-9][A-Z]
/// part2: [0-9][A-Z]{0,3}
/// ```
///
/// Examples: JA1ABC, 3Y0Z, W1AW, VK2RG/P
pub fn is_standard_callsign(call: &str) -> bool {
    is_standard_callsign_trimmed(call.trim())
}

/// [`is_standard_callsign`] of a call with no whitespace at either end.
fn is_standard_callsign_trimmed(call: &str) -> bool {
    // Strip /R or /P suffix
    let base = if call.ends_with("/R") || call.ends_with("/P") {
        &call[..call.len() - 2]
    } else {
        call
    };

    let b = base.as_bytes();
    if b.is_empty() || b.len() > 6 {
        return false;
    }

    // Find the boundary: part2 starts with a digit followed by letters
    // Scan from right to find the digit that starts part2
    // part2 = [0-9][A-Z]{0,3}
    let mut split = None;
    for i in (0..b.len()).rev() {
        if b[i].is_ascii_digit() {
            // Check remaining chars after this digit are all A-Z
            if b[i + 1..].iter().all(|&c| c.is_ascii_uppercase()) {
                split = Some(i);
                break;
            }
        }
    }
    let split = match split {
        Some(s) => s,
        None => return false,
    };

    let part1 = &b[..split];
    let part2 = &b[split..]; // [0-9][A-Z]{0,3}

    // Validate part2: digit + 0-3 uppercase letters
    if part2.is_empty() || !part2[0].is_ascii_digit() {
        return false;
    }
    if part2.len() > 4 {
        return false;
    }
    if !part2[1..].iter().all(|c| c.is_ascii_uppercase()) {
        return false;
    }

    // Validate part1: [A-Z]{0,2} | [A-Z][0-9] | [0-9][A-Z]
    match part1.len() {
        0 => true, // empty part1 is allowed
        1 => part1[0].is_ascii_uppercase() || part1[0].is_ascii_digit(),
        2 => {
            let (a, b) = (part1[0], part1[1]);
            (a.is_ascii_uppercase() && b.is_ascii_uppercase()) // [A-Z][A-Z]
            || (a.is_ascii_uppercase() && b.is_ascii_digit())  // [A-Z][0-9]
            || (a.is_ascii_digit() && b.is_ascii_uppercase()) // [0-9][A-Z]
        }
        _ => false,
    }
}

/// `call` (after trimming) is longer than 3 characters and ends in `/R` or `/P`: the test
/// `stdcall_suffix`, `ft8_a8d`, `getmsg` and `q65_set_list` all make before they look at a
/// suffix (`n.gt.3`, `c12(n-1:n).eq.'/R' .or. ...'/P'`). [`is_standard_callsign`] already
/// behaves as `stdcall_suffix` (v3.3.0-beta13) for real calls: it strips one suffix, and a `/` left
/// (`K1ABC/R/P`, `PJ4/K1ABC/P`) means a compound call, which is refused.
#[cfg_attr(
    not(any(
        feature = "q65",
        all(feature = "ft8", any(feature = "fft-rustfft", feature = "fft-extern"))
    )),
    allow(dead_code)
)]
pub(crate) fn has_rp_suffix(call: &str) -> bool {
    let c = call.trim();
    c.len() > 3 && (c.ends_with("/R") || c.ends_with("/P"))
}

/// Check if a string has the structure of an amateur radio callsign base
/// (without portable/CEPT modifiers).
///
/// ITU Radio Regulations Article 19: a callsign consists of
/// `[prefix][digit][suffix]` where:
/// - prefix: 1-3 alphanumeric chars, at least one letter
/// - digit: one separating digit
/// - suffix: 1-4 uppercase letters (1x1 special stations have 1 letter)
fn is_base_callsign(s: &str) -> bool {
    let b = s.as_bytes();
    if b.len() < 2 || b.len() > 7 {
        return false;
    }

    // Find the rightmost digit followed by only letters — that's the
    // separating digit between prefix and suffix.
    let mut split = None;
    for i in (0..b.len()).rev() {
        if b[i].is_ascii_digit() && b[i + 1..].iter().all(|c| c.is_ascii_uppercase()) {
            split = Some(i);
            break;
        }
    }
    let split = match split {
        Some(s) if s + 1 < b.len() => s, // must have ≥1 letter suffix
        _ => return false,
    };

    let prefix = &b[..split];
    let suffix = &b[split + 1..];

    // Prefix: 1-3 chars, alphanumeric, at least one letter
    if prefix.is_empty() || prefix.len() > 3 {
        return false;
    }
    if !prefix.iter().all(|c| c.is_ascii_alphanumeric()) {
        return false;
    }
    if !prefix.iter().any(|c| c.is_ascii_alphabetic()) {
        return false;
    }

    // Suffix: 1-4 uppercase letters
    suffix.len() <= 4 && suffix.iter().all(|c| c.is_ascii_uppercase())
}

/// [`is_base_callsign`]'s shape - a prefix of [`C58_MAX_PREFIX`] characters at most holding a letter, a **number part**, a
/// letters-only suffix - without its length limits, up to the 11 characters of the `i3=4` `c58` field (`packjt77.f90`
/// `pack58`). Only [`Wsjt77Fields::is_plausible`]'s `Nonstandard` arm uses it.
///
/// The number part is the **whole digit run** that ends at the rightmost digit, of up to [`C58_MAX_DIGIT_RUN`] digits; a longer
/// run is not a callsign's number and is refused (`AB1234CD`, `A12345B`). It used to be the rightmost digit alone, so the
/// special-event stations `DM100ZM` and `LZ365BM`, which `jt9` decodes (`ft8_lib/test/wav/20m_busy`: 28 reference decodes, 25 of
/// them refused here), had the prefix `DM10` and `LZ36`, four characters. Both have a run of three digits, which is therefore the
/// least that clears them (run 2 refuses both). A callsign without a digit (`ZNEWVJUSXYW`, a phantom of the same corpus) stays
/// refused.
fn is_c58_special_call(s: &str) -> bool {
    let b = s.as_bytes();
    if b.len() < 3 || b.len() > 11 {
        return false;
    }
    let Some(last) = b.iter().rposition(|c| c.is_ascii_digit()) else {
        return false;
    };
    let mut first = last;
    while first > 0 && b[first - 1].is_ascii_digit() {
        first -= 1;
    }
    let (prefix, suffix) = (&b[..first], &b[last + 1..]);
    last + 1 - first <= C58_MAX_DIGIT_RUN
        && (1..=C58_MAX_PREFIX).contains(&prefix.len())
        && prefix.iter().all(|c| c.is_ascii_alphanumeric())
        && prefix.iter().any(|c| c.is_ascii_alphabetic())
        && !suffix.is_empty()
        && suffix.iter().all(|c| c.is_ascii_uppercase())
}

/// The longest digit run [`is_c58_special_call`] takes as a call's number part.
const C58_MAX_DIGIT_RUN: usize = 3;
/// The longest prefix [`is_c58_special_call`] takes (the characters before the number part).
const C58_MAX_PREFIX: usize = 3;

/// Check whether a string is a valid FT8 callsign (standard or non-standard).
///
/// Accepts callsigns per ITU Radio Regulations and FT8 encoding:
///
/// 1. **Standard** (pack28 format): handled by [`is_standard_callsign`].
/// 2. **Base callsign** without modifiers: e.g. `3DA0WPX` (7-char, Type 4).
/// 3. **Compound callsign** with `/`:
///    - `CALL/mod`: portable/mobile (`JA1ABC/P`, `JA1ABC/1`, `JA1ABC/QRP`)
///    - `prefix/CALL`: CEPT (`F/JA1ABC`, `ZS6/JA1ABC`)
///    - At least one side must be a valid base callsign; the other must be
///      a short modifier (1-3 alphanumeric chars).
pub fn is_valid_callsign(call: &str) -> bool {
    is_standard_callsign(call) || is_slashed_callsign(call)
}

/// [`is_valid_callsign`] of a word with no whitespace at either end (a [`Word`] of [`unpack77_lite`]): the same verdict
/// without [`is_standard_callsign`]'s `trim` (Unicode whitespace tables in a no_std image, `docs/notes/ICAP_FIT.md`).
fn is_valid_callsign_word(call: &str) -> bool {
    is_standard_callsign_trimmed(call) || is_slashed_callsign(call)
}

/// [`is_valid_callsign`]'s rule for a call that is not standard: one base callsign, or two parts split by one `/` (a base and
/// a short modifier, either way round, or two bases). Reads the bytes: no `split`, no `Vec`.
fn is_slashed_callsign(call: &str) -> bool {
    let Some(i) = call.bytes().position(|c| c == b'/') else {
        return is_base_callsign(call);
    };
    let (a, b) = (&call[..i], &call[i + 1..]);
    if b.bytes().any(|c| c == b'/') {
        return false;
    }
    let a_base = is_base_callsign(a);
    let b_base = is_base_callsign(b);
    // Short modifier: 1-3 alphanumeric chars (P, M, MM, AM, QRP, 1, etc.)
    let a_mod =
        !a.is_empty() && a.len() <= 3 && a.as_bytes().iter().all(|c| c.is_ascii_alphanumeric());
    let b_mod =
        !b.is_empty() && b.len() <= 3 && b.as_bytes().iter().all(|c| c.is_ascii_alphanumeric());

    (a_base && b_mod) || (a_mod && b_base) || (a_base && b_base)
}

/// Whether a callsign is grammatical enough to be one: [`is_valid_callsign`],
/// which is what gates the crate's plausibility verdict on a decoded message.
///
/// Until #612 this also judged the **prefix**: a one-letter prefix had to be
/// one of F G I K M N R W, and a letter+digit prefix had to be in an 82-entry
/// ITU table. The table was added when `Z74QTJ/R` and `Q1FOO` came out of the
/// `qso3_busy` busy-band decode, back when the OSD handed back a wrong
/// codeword on 22 % of noise draws (#456). It is gone because, measured on
/// 2026-10-09:
///
/// - it rejected 13 of 100 303 callsigns spotted on PSK Reporter in FT4/FT8
///   (0.013 %), all special-event stations (`J42A`, `L22D`, `U1BD`, `U5WAR`,
///   …), and the table lacked 57 of the 138 letter+digit prefixes `cty.dat`
///   lists;
/// - with it switched off nothing else moved: tier C for FT8 and FT4 (every
///   crossing +0.00 dB, unexpected decodes unchanged), the busy-band corpus
///   (identical hits and extras, noise-only files included), `qso3_busy` and
///   the FT4 golden at every request shape, and 3 000 FT4 noise slots (6
///   phantoms with it, 6 without; the whole verdict off gives 7). The phantoms
///   the verdict does remove are removed by the grammar check.
///
/// WSJT-X's `ft8b.f90` has no prefix check either.
pub fn is_plausible_callsign(call: &str) -> bool {
    is_valid_callsign(call)
}

// ── Packing (encode) ────────────────────────────────────────────────────────

/// Pack a callsign into a 28-bit token (inverse of `unpack28`).
///
/// Supports `"DE"`, `"QRZ"`, `"CQ"`, a directed CQ (`"CQ DX"`, `"CQ POTA"`: one to four
/// letters, or `"CQ 123"`: three digits) and standard 3-6 character callsigns (e.g.
/// `"JQ1QSO"`, `"3Y0Z"`). Input is upper-cased, as `pack77` does to the whole message.
///
/// The bits are `pack28_core`'s (`packjt77.f90:882-1001`): a directed-CQ word is
/// right-justified in four characters (`c4=adjustr(c4)`), so `CQ DX` packs `"  DX"`, not
/// `"DX  "`. A standard callsign is judged by
/// `pack77_c28_standard_shape` (`packjt77_grammar.f90:743`); one that is not standard
/// (a hash, a `/R`, `/P` or other non-standard call) gives `None`: its 28 bits are a hash
/// that [`pack77_message`] works out in the context of the message.
pub fn pack28(call: &str) -> Option<u32> {
    let call = call.trim().to_ascii_uppercase();
    let c13 = match call.as_str() {
        "DE" | "QRZ" | "CQ" => call.clone(),
        _ => match call.strip_prefix("CQ ") {
            // `CQ_xxxx`, the token `pack77_parse_type12_source` hands `pack28_core`.
            Some(m) => {
                let m = m.trim();
                if !message::valid_cq_modifier(m) {
                    return None;
                }
                format!("CQ_{m}")
            }
            None => {
                if !c28_standard_shape(&call) {
                    return None;
                }
                call.clone()
            }
        },
    };
    let n28 = message::pack28_token(&c13);
    // A standard call or a special token, never a hash.
    (!(NTOKENS..NTOKENS + MAX22).contains(&n28)).then_some(n28)
}

/// The 28-bit field of a `<CALL>` hash token (`NTOKENS + hash22`, `packjt77.f90` `pack28`), for an
/// AP lock: the call's own hash, no table. `None` for a token [`valid_hash_call_token`] refuses
/// and for `<...>`, which names no call.
pub(crate) fn pack28_hash(tok: &str) -> Option<u32> {
    let t = tok.trim().to_ascii_uppercase();
    (valid_hash_call_token(&t) && t != "<...>").then(|| message::pack28_token(&t))
}

/// Pack a 4-character Maidenhead grid locator into a 15-bit index.
pub fn pack_grid4(grid: &str) -> Option<u32> {
    let g = grid.as_bytes();
    if g.len() != 4 {
        return None;
    }
    let j1 = g[0].to_ascii_uppercase().wrapping_sub(b'A') as u32;
    let j2 = g[1].to_ascii_uppercase().wrapping_sub(b'A') as u32;
    let j3 = g[2].wrapping_sub(b'0') as u32;
    let j4 = g[3].wrapping_sub(b'0') as u32;
    if j1 > 17 || j2 > 17 || j3 > 9 || j4 > 9 {
        return None;
    }
    Some(((j1 * 18 + j2) * 10 + j3) * 10 + j4)
}

/// Pack a Type 1 standard message: `"CALL1 CALL2 GRID"`.
///
/// `grid` must be a valid 4-character Maidenhead locator (`RR73` is one); the rest is
/// [`pack77`]. As there, a non-CQ `RR73` packs as the acknowledgment `MAXGRID4 + 3`
/// (32403), not as the grid 32373 (WSJT-X v3.3.0-beta4 `pack77_parse_type12_source`);
/// after `CQ` it stays the grid. Returns the 77-bit message array.
pub fn pack77_type1(call1: &str, call2: &str, grid: &str) -> Option<[u8; 77]> {
    pack_grid4(grid)?;
    pack77(call1, call2, grid)
}

/// The 77 bits [`pack77_message`] gives for `text` when its type is one of `types` (`i3`);
/// `None` when it is another type or rc1 refuses the text.
fn pack_text_of_type(text: &str, types: &[u8]) -> Option<[u8; 77]> {
    let p = pack77_message(text, &Pack77Options::new()).ok()?;
    types.contains(&p.i3).then_some(p.bits)
}

/// `true` for one word (no blank inside once trimmed).
fn one_word(s: &str) -> bool {
    let s = s.trim();
    !s.is_empty() && !s.contains(char::is_whitespace)
}

/// Pack a Type 1 / Type 2 standard message with any report/grid field: the text
/// `"{call1} {call2} {report}"` packed as WSJT-X v3.2.0-rc1 packs it.
///
/// `report` can be:
/// - A 4-char grid locator: `"PM95"`
/// - A dB signal report: `"-12"`, `"+05"` (-50 to +49 and more, as `pack77_report_index`)
/// - An R-prefixed report: `"R-12"`, `"R+05"`, or `"R EN37"`
/// - A standard response: `"RRR"`, `"RR73"`, `"73"`
/// - Empty string (no report)
///
/// `call1` may be `CQ`, `DE`, `QRZ` or a directed CQ (`"CQ DX"`, `"CQ POTA"`, `"CQ 123"`);
/// either call may carry a `/R` or `/P` suffix, or be a `<CALL>` hash of up to 11
/// characters. A `/P` on either makes the message Type 2 (`i3=2`).
///
/// This is `pack77_1_candidate` (`packjt77.f90:2305-2340`, with `pack77_parse_type12_source`,
/// `packjt77_grammar.f90:817-896`) through [`pack77_message`], the one implementation of the
/// form: same bits, and the same refusals (`None` for what rc1 packs as another type, or
/// reads back differently; for example a report after `CQ`, which rc1 sends as free
/// text, `CQ 12` with two digits, or a text that is DXpedition, Field Day or WSPR shaped).
/// Before, a directed CQ was left-justified (`CQ DX` read the same but sent other bits
/// than rc1), a hashed or `/R` call with a `+50` report was refused, and `CQ` + report was
/// accepted.
///
/// # Examples
/// ```
/// # use mfsk_core::msg::wsjt77::{pack77, unpack77};
/// let msg = pack77("CQ", "JA1ABC", "PM95").unwrap();
/// let msg = pack77("JA1ABC", "3Y0Z", "-12").unwrap();
/// let msg = pack77("3Y0Z", "JA1ABC", "R-12").unwrap();
/// let msg = pack77("JA1ABC", "3Y0Z", "RR73").unwrap();
/// let msg = pack77("CQ SOTA", "JA1ABC/P", "PM95").unwrap();
/// assert_eq!(unpack77(&msg).unwrap(), "CQ SOTA JA1ABC/P PM95");
/// ```
pub fn pack77(call1: &str, call2: &str, report: &str) -> Option<[u8; 77]> {
    let (call1, call2, report) = (call1.trim(), call2.trim(), report.trim());
    // A piece is a word, or `CQ word` for call 1, so no text can be cut another way.
    let c1_words = call1.split_whitespace().count();
    if !(one_word(call1) || (c1_words == 2 && call1.to_ascii_uppercase().starts_with("CQ ")))
        || !one_word(call2)
        || report.split_whitespace().count() > 2
    {
        return None;
    }
    let text = format!("{call1} {call2} {report}");
    pack_text_of_type(text.trim_end(), &[1, 2])
}

/// Pack a Type 4 message: one non-standard callsign + one hashed standard
/// callsign, or `CQ nonstd`. The text `"<std_call> nonstd report"` (or `"CQ nonstd"`)
/// packed as WSJT-X v3.2.0-rc1 packs it (`pack77_4_candidate`, `packjt77.f90:2377-2404`,
/// with `pack77_parse_type4_source`, `packjt77_grammar.f90:1056-1109`).
///
/// # Arguments
/// * `nonstd` — non-standard callsign (5-11 chars from C38 alphabet, not a standard call)
/// * `std_call` — the call sent as a 12-bit hash (brackets optional; ignored when `is_cq`)
/// * `report` — `""`, `"RRR"`, `"RR73"`, or `"73"`
/// * `is_cq` — if true, packs `"CQ nonstd"` (CQ flag set)
///
/// # Layout (77 bits)
/// ```text
/// [12-bit hash][58-bit base-38 nonstd][1-bit iflip][2-bit nrpt][1-bit icq][3-bit i3=4]
/// ```
/// The 12-bit field of a CQ is the hash of `nonstd` itself (`hash_token=c11`,
/// `pack77_4_candidate`, `packjt77.f90:2377-2404`); it used to be zero. The signature carries no
/// order, so the hash comes first (`iflip = 0`); for `nonstd <std_call>` (`iflip = 1`) use
/// [`pack77_message`]. A `nonstd` that is a standard call is refused (rc1 sends such a
/// pair as type 1).
pub fn pack77_type4(nonstd: &str, std_call: &str, report: &str, is_cq: bool) -> Option<[u8; 77]> {
    let nonstd = nonstd.trim();
    if !one_word(nonstd) {
        return None;
    }
    let text = if is_cq {
        format!("CQ {nonstd}")
    } else {
        let std_call = std_call
            .trim()
            .trim_start_matches('<')
            .trim_end_matches('>');
        if !one_word(std_call) {
            return None;
        }
        let report = report.trim();
        if !report.is_empty() && !one_word(report) {
            return None;
        }
        format!("<{std_call}> {nonstd} {report}")
    };
    pack_text_of_type(text.trim_end(), &[4])
}

/// Pack a free-text message (Type 0, n3=0), `pack77_free_text_exact`
/// (`packjt77.f90:719-729`): at most 13 characters from the FREE_TEXT alphabet
/// (`0-9 A-Z + - . / ?` and space), after the upper-casing and blank collapsing of
/// `pack77_normalized_message` (`:785-803`). The empty text is the blank message (71 zero
/// bits), as upstream packs it.
///
/// This is the free-text form only, whatever the text is: `"CQ K1ABC FN42"` stays free
/// text here, where [`pack77_message`] makes it a type 1.
///
/// # Examples
/// ```
/// # use mfsk_core::msg::wsjt77::{pack77_free_text, unpack77};
/// let msg = pack77_free_text("JA/TK-001").unwrap();
/// assert_eq!(unpack77(&msg).unwrap(), "JA/TK-001");
/// ```
pub fn pack77_free_text(text: &str) -> Option<[u8; 77]> {
    packtext77(&message::normalized_message(text))
}

/// `packtext77` (`packjt77.f90`) of an already normalized text: up to 13 characters of the
/// free-text alphabet, right-justified, as a base-42 number in the first 71 bits.
fn packtext77(norm: &str) -> Option<[u8; 77]> {
    let bytes = norm.as_bytes();
    if bytes.len() > 13 {
        return None;
    }

    // Right-justified in 13 characters, leading spaces: `packtext77` does
    // `w=adjustr(c13)`. Trailing spaces gave a different 71-bit number than WSJT-X's for the same
    // text. A receiver trims both (`unpack_free_text`; upstream `adjustl`), so the text read
    // back was the same, which is how this went unnoticed; a *list* of exact codewords, as
    // Q65's full-AP list is, or a comparison with upstream's bits, sees the difference.
    let mut padded = [b' '; 13];
    let lead = 13 - bytes.len();
    for (i, &b) in bytes.iter().enumerate() {
        padded[lead + i] = b;
    }

    // Encode as base-42 number (fits in 71 bits: 42^13 ≈ 2^71.4)
    let mut n: u128 = 0;
    for &ch in &padded {
        let idx = FREE_TEXT.iter().position(|&c| c == ch)? as u128;
        n = n * 42 + idx;
    }

    let mut msg = [0u8; 77];
    for i in 0..71 {
        msg[i] = ((n >> (70 - i)) & 1) as u8;
    }
    // bits 71-76 = 0 (i3=0, n3=0) — already zero
    Some(msg)
}

// ── WSPR-type messages (i3=0, n3=6): the transmit side ──────────────────────
//
// FST4W sends the 50-bit prefix of a 77-bit `i3=0, n3=6` message
// (`genfst4.f90:49-51,66-71`). Ported from `lib/77bit/packjt77.f90` at
// `v3.3.0-beta1` (`pack77_06_candidate`, `take_candidate`'s round-trip gate,
// `pack77_failed_preferred_wspr_shape`), `packjt77_grammar.f90`
// (`pack77_parse_wspr_source`, `pack77_wspr_affix_index`, `pack77_grid6_wspr_index`)
// and `packjt77_schema.f90` (`encode_pack77_wspr_type{1,2,3}`).
//
// What the upstream encoder tries before `pack77_06_candidate` (DXpedition 0.1,
// Field Day 0.3/0.4, telemetry 0.5) needs a `;`, four or five words, or a single
// word, so none of them can claim a message of the two or three words a WSPR
// type has; and a message this does not accept is, for `genfst4`, a bad message
// whichever other type would have taken it (`genfst4.f90:62-65`). So only the
// 0.6 family is ported here.

/// `PACK77_BASE36` (`packjt77_grammar.f90:15`).
const BASE36: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
/// `PACK77_WSPR_NZZZ` (`packjt77_grammar.f90:9`): type-2 affixes at or above this
/// are suffixes.
const WSPR_NZZZ: u32 = 46_656;

/// `pack77_split_source_tokens`: upper-cases, collapses blanks (and NULs), and
/// splits into at most `max_words` words of at most 13 characters.
fn split_source_tokens(msg: &str, max_words: usize) -> Option<Vec<String>> {
    let mut words: Vec<String> = Vec::new();
    let mut prev_blank = true;
    for c in msg.bytes() {
        let c = if c == 0 { b' ' } else { c.to_ascii_uppercase() };
        if c == b' ' {
            prev_blank = true;
            continue;
        }
        if prev_blank {
            if words.len() == max_words {
                return None;
            }
            words.push(String::new());
        }
        prev_blank = false;
        let w = words.last_mut()?;
        if w.len() == 13 {
            return None;
        }
        w.push(c as char);
    }
    Some(words)
}

/// `pack77_c28_standard_shape` (`packjt77_grammar.f90:743`).
fn c28_standard_shape(tok: &str) -> bool {
    let b = tok.as_bytes();
    let n = b.len();
    if !(3..=6).contains(&n) {
        return false;
    }
    if !b
        .iter()
        .all(|&c| c.is_ascii_uppercase() || c.is_ascii_digit())
    {
        return false;
    }
    // iarea: the last digit at 1-based position >= 2
    let Some(iarea) = (2..=n).rev().find(|&i| b[i - 1].is_ascii_digit()) else {
        return false;
    };
    if iarea != 2 && iarea != 3 {
        return false;
    }
    let npdig = b[..iarea - 1].iter().filter(|c| c.is_ascii_digit()).count();
    let nplet = b[..iarea - 1]
        .iter()
        .filter(|c| c.is_ascii_uppercase())
        .count();
    if nplet == 0 || npdig >= iarea - 1 {
        return false;
    }
    let tail = &b[iarea..];
    tail.iter().all(|c| c.is_ascii_uppercase()) && tail.len() <= 3
}

/// `pack77_type12_standard_call`: the standard shape, and not a Q prefix.
fn type12_standard_call(tok: &str) -> bool {
    c28_standard_shape(tok) && !tok.starts_with('Q')
}

fn all_digits(tok: &str) -> bool {
    !tok.is_empty() && tok.bytes().all(|c| c.is_ascii_digit())
}

/// `pack77_is_grid4`: `[A-R][A-R][0-9][0-9]`.
fn is_grid4(g: &str) -> bool {
    let b = g.as_bytes();
    b.len() == 4
        && (b'A'..=b'R').contains(&b[0])
        && (b'A'..=b'R').contains(&b[1])
        && b[2].is_ascii_digit()
        && b[3].is_ascii_digit()
}

/// `pack77_is_grid6(grid6, allow_grid4=.true.)`: a grid4, or a grid4 plus two
/// letters `A`..`X`.
fn is_grid6_or_4(g: &str) -> bool {
    let b = g.as_bytes();
    match b.len() {
        4 => is_grid4(g),
        6 => is_grid4(&g[..4]) && b[4..].iter().all(|c| (b'A'..=b'X').contains(c)),
        _ => false,
    }
}

/// `pack77_valid_hash_call_token`: `<...>` of 5 to 13 characters with no inner
/// bracket.
fn valid_hash_call_token(tok: &str) -> bool {
    let b = tok.as_bytes();
    let n = b.len();
    (5..=13).contains(&n)
        && b[0] == b'<'
        && b[n - 1] == b'>'
        && !b[1..n - 1].iter().any(|&c| c == b'<' || c == b'>')
}

/// Round to nearest, halves away from zero, on an `f32` (Fortran `nint`).
/// Integer-based because `f32::round` is `std`-only and this file builds
/// without `std`.
fn nint_f32(x: f32) -> i32 {
    let t = x as i32;
    let frac = x - t as f32;
    if x >= 0.0 {
        if frac >= 0.5 { t + 1 } else { t }
    } else if frac <= -0.5 {
        t - 1
    } else {
        t
    }
}

/// `pack77_parse_wspr_dbm`: a power in whole dBm that survives the 5-bit
/// `nint(0.3·dBm)` round trip (0, 3, 7, 10, 13, 17, … 60), as `idbm`.
fn parse_wspr_dbm(tok: &str) -> Option<u32> {
    if !all_digits(tok) || (tok.len() > 1 && tok.starts_with('0')) {
        return None;
    }
    let dbm: i32 = tok.parse().ok()?;
    if !(0..=60).contains(&dbm) {
        return None;
    }
    let idbm = nint_f32(0.3f32 * dbm as f32);
    (nint_f32(idbm as f32 * 10.0 / 3.0) == dbm).then_some(idbm as u32)
}

/// `pack77_wspr_affix_index`: the 16-bit add-on of a type-2 message, for a
/// token `PFX/CALL` (slash at 1-based `slash`, at most 4) or `CALL/SFX`.
fn wspr_affix_index(tok: &[u8], slash: usize) -> Option<u32> {
    let n = tok.len();
    if slash <= 4 && n - slash < 3 {
        return None;
    }
    if slash > 4 && n - slash > 3 {
        return None;
    }
    let idx = |c: u8| BASE36.iter().position(|&x| x == c).map(|p| p as u32);
    let mut chars = tok[..slash - 1].iter().chain(&tok[slash..]);
    if !chars.all(|&c| idx(c).is_some()) {
        return None;
    }
    if slash <= 4 {
        let mut npfx = idx(tok[0])?;
        if slash >= 3 {
            npfx = 36 * npfx + idx(tok[1])?;
        }
        if slash == 4 {
            npfx = 36 * npfx + idx(tok[2])?;
        }
        Some(npfx)
    } else {
        let s = &tok[slash..];
        let npfx = match s.len() {
            1 => idx(s[0])?,
            2 => 36 * idx(s[0])? + idx(s[1])?,
            3 => {
                if !s[2].is_ascii_digit() {
                    return None;
                }
                360 * idx(s[0])? + 10 * idx(s[1])? + idx(s[2])?
            }
            _ => 0,
        };
        Some(npfx + WSPR_NZZZ)
    }
}

/// `pack77_wspr_affix_text`: the affix a 16-bit add-on stands for, and whether it
/// is a prefix. Leading zeros do not survive it.
fn wspr_affix_text(npfx: u32) -> Option<(String, bool)> {
    let ch = |i: u32| BASE36[i as usize] as char;
    if npfx < WSPR_NZZZ {
        let mut n = npfx;
        let mut digits: Vec<char> = Vec::new();
        for _ in 0..3 {
            digits.push(ch(n % 36));
            n /= 36;
            if n == 0 {
                break;
            }
        }
        return Some((digits.into_iter().rev().collect(), true));
    }
    let n = npfx - WSPR_NZZZ;
    let text: String = if n <= 35 {
        [ch(n)].into_iter().collect()
    } else if n <= 1295 {
        [ch(n / 36), ch(n % 36)].into_iter().collect()
    } else if n <= 12_959 {
        [ch(n / 360), ch((n / 10) % 36), ch(n % 10)]
            .into_iter()
            .collect()
    } else {
        return None;
    };
    Some((text, false))
}

/// `ihashcall(c13, m)` of `packjt77.f90:491`. Not [`ihashcall`]: that maps a
/// character outside the base-38 alphabet to index 0, upstream's `index(...)-1`
/// gives -1, and a hashed token may contain one (`<K1ABC-1>`).
fn ihashcall_upstream(call: &str, m: u32) -> u32 {
    const C38: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/";
    let b = call.as_bytes();
    let mut n8: u64 = 0;
    for i in 0..11 {
        let c = b.get(i).copied().unwrap_or(b' ');
        let j: i64 = C38.iter().position(|&x| x == c).map_or(-1, |p| p as i64);
        n8 = n8.wrapping_mul(38).wrapping_add(j as u64);
    }
    (n8.wrapping_mul(47_055_833_459) >> (64 - m)) as u32
}

/// `normalize_hash_call` + `pack77_hash_index`: the 22-bit hash of the call in a
/// `<CALL>` token, and the call itself (the staged call the round-trip gate
/// matches an unresolved `<...>` against). `None` for `<...>` or a call shorter
/// than 3 characters.
fn hash_call_index(tok: &str, nbits: u32) -> Option<(u32, String)> {
    if tok.starts_with("<...>") || !valid_hash_call_token(tok) {
        return None;
    }
    let call = &tok[1..tok.len() - 1];
    if call.len() < 3 {
        return None;
    }
    Some((ihashcall_upstream(call, nbits), call.to_string()))
}

/// Write `value` MSB first into the 1-based bit range `start..start+width`.
fn put_bits(bits: &mut [u8; 77], start: usize, width: usize, value: u64) {
    for i in 0..width {
        bits[start - 1 + i] = ((value >> (width - 1 - i)) & 1) as u8;
    }
}

/// `pack77_grid6_wspr_index`: base 25 for the subsquare letters, 24·25+24 for a
/// four-character grid.
fn grid6_wspr_index(g: &str) -> u32 {
    let b = g.as_bytes();
    let g4 = pack_grid4(&g[..4]).unwrap_or(0);
    let sub = if b.len() == 4 {
        24 * 25 + 24
    } else {
        (b[4] - b'A') as u32 * 25 + (b[5] - b'A') as u32
    };
    g4 * 25 * 25 + sub
}

/// The `i3=0, n3=6` tail of the 77 bits: 21 zero bits, `n3 = 6`, `i3 = 0`.
fn put_wspr_tail(bits: &mut [u8; 77]) {
    put_bits(bits, 72, 3, 6);
    put_bits(bits, 75, 3, 0);
}

/// The round-trip gate `take_candidate` applies
/// (`pack77_gate_message_checks`, `packjt77_grammar.f90:641`): the 77 bits must
/// unpack, with an empty hash table, to the words that were asked for — a hashed
/// call may come back as `<...>` when the staged call is the one asked for.
fn wspr_round_trips(input: &str, bits: &[u8; 77], staged: Option<&str>) -> bool {
    let Some(decoded) = unpack77(bits) else {
        return false;
    };
    let (Some(iw), Some(dw)) = (
        split_source_tokens(input, 19),
        split_source_tokens(&decoded, 19),
    ) else {
        return false;
    };
    if iw.len() != dw.len() {
        return false;
    }
    let mut nrender = 0usize;
    for (i, (a, d)) in iw.iter().zip(&dw).enumerate() {
        if i > 0 {
            nrender += 1;
        }
        if a == d {
            nrender += d.len();
        } else if *d == "<...>" {
            let body = if a.len() >= 2 && a.starts_with('<') && a.ends_with('>') {
                if a.len() > 2 { &a[1..a.len() - 1] } else { "" }
            } else {
                a.as_str()
            };
            if staged != Some(body) || body.len() > 11 {
                return false;
            }
            nrender += body.len() + 2;
        } else if d.as_str() == alloc::format!("<{a}>") {
            nrender += d.len();
        } else {
            return false;
        }
        if nrender > 37 {
            return false;
        }
    }
    true
}

/// Pack a WSPR-type message (`CALL GRID4 DBM`, `PFX/CALL DBM`, `CALL/SFX DBM`,
/// and with `prefer_50bit` also `<CALL> GRID6`) into the 77 bits `genfst4` builds
/// for FST4W: `i3 = 0, n3 = 6`, of which the first 50 are transmitted.
///
/// `None` is a message `genfst4` calls bad: it is not one of those forms, a
/// field is out of range, or the bits do not unpack to what was asked for.
/// `pack77_06_candidate` of WSJT-X v3.3.0-beta1; the type-3 form needs
/// `prefer_50bit` because only FST4W wants `n3 = 6` for it
/// (`packjt77.f90:2593`).
pub fn pack77_wspr(text: &str, prefer_50bit: bool) -> Option<[u8; 77]> {
    // `character*37` in `genfst4`
    let text = text.get(..text.len().min(37)).unwrap_or(text);
    if !text.is_ascii() {
        return None;
    }
    let w = split_source_tokens(text, 3)?;
    let mut bits = [0u8; 77];
    let mut staged: Option<String> = None;
    match w.len() {
        3 => {
            // Type 1: CALL GRID4 DBM
            if !type12_standard_call(&w[0]) || !is_grid4(&w[1]) {
                return None;
            }
            let idbm = parse_wspr_dbm(&w[2])?;
            put_bits(&mut bits, 1, 28, pack28(&w[0])? as u64);
            put_bits(&mut bits, 29, 15, pack_grid4(&w[1])? as u64);
            put_bits(&mut bits, 44, 5, idbm as u64);
        }
        2 => {
            let (m1, m2) = (w[0].len(), w[1].len());
            let mut done = false;
            if (5..=10).contains(&m1) && m2 <= 2 {
                let t = w[0].as_bytes();
                if let Some(slash) = w[0].find('/').map(|p| p + 1)
                    && slash >= 2
                    && slash < m1
                    && !w[0][slash..].contains('/')
                {
                    let base = if slash <= 4 {
                        &w[0][slash..]
                    } else {
                        &w[0][..slash - 1]
                    };
                    if type12_standard_call(base) {
                        // Type 2: PFX/CALL DBM or CALL/SFX DBM
                        let idbm = parse_wspr_dbm(&w[1])?;
                        let npfx = wspr_affix_index(t, slash)?;
                        // `pack77_wspr_affix_text` must give the affix back
                        // (so `0K/K1ABC`, whose leading zero it drops, is refused)
                        let (text, is_prefix) = wspr_affix_text(npfx)?;
                        let affix = if slash <= 4 {
                            if !is_prefix {
                                return None;
                            }
                            &w[0][..slash - 1]
                        } else {
                            if is_prefix {
                                return None;
                            }
                            &w[0][slash..]
                        };
                        if text != affix {
                            return None;
                        }
                        put_bits(&mut bits, 1, 28, pack28(base)? as u64);
                        put_bits(&mut bits, 29, 16, npfx as u64);
                        put_bits(&mut bits, 45, 5, idbm as u64);
                        put_bits(&mut bits, 50, 1, 1);
                        done = true;
                    }
                }
            }
            if !done {
                // Type 3: <CALL> GRID6 (m1 5..12, m2 <= 6)
                if !prefer_50bit
                    || !(5..=12).contains(&m1)
                    || m2 > 6
                    || !valid_hash_call_token(&w[0])
                    || !is_grid6_or_4(&w[1])
                {
                    return None;
                }
                let (n22, call) = hash_call_index(&w[0], 22)?;
                put_bits(&mut bits, 1, 22, n22 as u64);
                put_bits(&mut bits, 23, 25, grid6_wspr_index(&w[1]) as u64);
                put_bits(&mut bits, 48, 3, 2);
                staged = Some(call);
            }
        }
        _ => return None,
    }
    put_wspr_tail(&mut bits);
    wspr_round_trips(text, &bits, staged.as_deref()).then_some(bits)
}

// ── Whole-message packing ────────────────────────────────────────────────────

mod message;
pub use message::{Pack77Error, Pack77Options, Packed77, pack77_message};

// ── Tests ────────────────────────────────────────────────────────────────────

#[cfg(test)]
mod report_format_tests {
    use super::fmt_report;

    /// WSJT-X renders both signs with two digits (`packjt77.f90:504`'s
    /// `i3.2`). Single-digit magnitudes are the only ones this ever got
    /// wrong, and they are common in real traffic.
    #[test]
    fn single_digit_reports_are_zero_padded_like_wsjtx() {
        assert_eq!(fmt_report(-8, 0), "-08");
        assert_eq!(fmt_report(-8, 1), "R-08");
        assert_eq!(fmt_report(8, 0), "+08");
        assert_eq!(fmt_report(8, 1), "R+08");
        assert_eq!(fmt_report(0, 0), "+00");
    }

    /// Two-digit magnitudes were already correct; pin them so a fix to
    /// the above can't regress them.
    #[test]
    fn two_digit_reports_are_unchanged() {
        assert_eq!(fmt_report(-23, 0), "-23");
        assert_eq!(fmt_report(-23, 1), "R-23");
        assert_eq!(fmt_report(15, 0), "+15");
        assert_eq!(fmt_report(-30, 0), "-30");
    }

    /// The exact strings real `jt9` printed for the four FT8 decodes
    /// that exposed this, on `qso3_busy.wav`.
    #[test]
    fn matches_the_jt9_strings_that_exposed_the_bug() {
        assert_eq!(
            format!("W1FC F5BZB {}", fmt_report(-8, 0)),
            "W1FC F5BZB -08"
        );
        assert_eq!(
            format!("WM3PEN EA6VQ {}", fmt_report(-9, 0)),
            "WM3PEN EA6VQ -09"
        );
        assert_eq!(
            format!("N1JFU EA6EE {}", fmt_report(-7, 1)),
            "N1JFU EA6EE R-07"
        );
        assert_eq!(
            format!("K1BZM EA3GP {}", fmt_report(-9, 0)),
            "K1BZM EA3GP -09"
        );
    }
}

#[cfg(test)]
mod tests {
    /// The text `unpack77` gives for 640 000 random payloads, 80 000 of each `i3` and of each `n3` of `i3 = 0`, as one FNV-1a
    /// digest, recorded on 2026-12-03 before the formatting was rewritten without `core::fmt` (`docs/notes/ICAP_FIT.md`).
    /// Fails if one character of one message changes, or a payload that unpacked stops unpacking (or the reverse).
    #[test]
    fn unpack77_text_digest_is_the_recorded_one() {
        const DIGEST: u64 = 0x12d8_853c_9be9_73f9;
        const UNPACKED: usize = 326_443;
        let (mut s, mut h, mut some) = (0x2545_f491u32, 0xcbf2_9ce4_8422_2325u64, 0usize);
        let mut eat = |b: u8| {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        };
        for i in 0..640_000u32 {
            let mut msg = [0u8; 77];
            for b in msg.iter_mut() {
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *b = (s >> 31) as u8;
            }
            let (i3, n3) = if i % 2 == 0 {
                (0, (i / 2) % 8)
            } else {
                ((i / 2) % 8, (i / 16) % 8)
            };
            for k in 0..3 {
                msg[74 + k] = ((i3 >> (2 - k)) & 1) as u8;
                if i3 == 0 {
                    msg[71 + k] = ((n3 >> (2 - k)) & 1) as u8;
                }
            }
            match super::unpack77(&msg) {
                Some(t) => {
                    some += 1;
                    t.bytes().for_each(&mut eat);
                    eat(0xff);
                }
                None => eat(0xfe),
            }
        }
        assert_eq!(
            (h, some),
            (DIGEST, UNPACKED),
            "digest {h:#018x}, unpacked {some}"
        );
    }

    #[test]
    fn divmod38_is_u64_division() {
        let mut x = 0x9e37_79b9_7f4a_7c15u64;
        let edges = [
            0,
            1,
            37,
            38,
            39,
            u64::from(u32::MAX),
            1 << 58,
            (1 << 58) - 1,
            u64::MAX,
            u64::MAX - 37,
        ];
        for n in edges.into_iter().chain((0..1_000_000).map(|_| {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            x >> (x % 64)
        })) {
            assert_eq!(divmod38(n), (n / 38, (n % 38) as u32), "{n}");
        }
    }

    /// Fails if [`super::unpack77_lite`] and `unpack77_fields(.., no table)` disagree on one payload: one `None` and not the
    /// other, or different calls, standard / RTTY pieces or `is_plausible` (and so [`super::unpack77_ok`], which is its
    /// `is_some`). 2 million random payloads spread over every `i3` / `n3`; every boundary of the 28-bit field (`DE` / `QRZ` /
    /// `CQ`, `CQ nnn`, `CQ XXXX`, the no-token gap, the hashes, the calls) in each call slot of each type, with random other
    /// bits; standard messages from a CQ with each report code; type 4 with its 58-bit call spelling a CQ, flipped and not.
    #[test]
    fn lite_is_unpack77_fields() {
        let ht = CallsignHashTable::new();
        let mut s = 0x9e37_79b9u32;
        let mut rnd = |msg: &mut [u8; 77]| {
            for b in msg.iter_mut() {
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *b = (s >> 31) as u8;
            }
        };
        let put = |msg: &mut [u8; 77], start: usize, len: usize, v: u64| {
            for k in 0..len {
                msg[start + k] = ((v >> (len - 1 - k)) & 1) as u8;
            }
        };
        let kind = |msg: &mut [u8; 77], i3: u32, n3: u32| {
            put(msg, 74, 3, u64::from(i3));
            if i3 == 0 {
                put(msg, 71, 3, u64::from(n3));
            }
        };
        let (mut n, mut ok) = (0usize, 0usize);
        let mut check = |msg: &[u8; 77]| {
            let full = unpack77_fields(msg, &ht);
            let lite = super::unpack77_lite(msg);
            assert_eq!(lite.is_some(), full.is_some(), "payload {msg:?}");
            assert_eq!(super::unpack77_ok(msg), full.is_some(), "payload {msg:?}");
            if let (Some(f), Some(l)) = (&full, &lite) {
                assert!(f.callsigns().eq(l.callsigns()), "calls of {f:?}");
                assert_eq!(f.standard_pieces(), l.standard_pieces(), "pieces of {f:?}");
                assert_eq!(f.is_plausible(), l.is_plausible(), "verdict on {f:?}");
            }
            n += 1;
            ok += usize::from(full.is_some());
        };
        let mut msg = [0u8; 77];
        for i in 0..2_000_000u32 {
            rnd(&mut msg);
            let (i3, n3) = if i % 2 == 0 {
                (0, (i / 2) % 8)
            } else {
                ((i / 2) % 8, 0)
            };
            kind(&mut msg, i3, n3);
            check(&msg);
        }
        let edges: &[u32] = &[
            0,
            1,
            2,
            3,
            4,
            1002,
            1003,
            1004,
            532_443,
            532_444,
            NTOKENS - 1,
            NTOKENS,
            NTOKENS + 1,
            NTOKENS + MAX22 - 1,
            NTOKENS + MAX22,
            NTOKENS + MAX22 + 1,
            (1 << 28) - 1,
        ];
        // (i3, n3, the call fields' starts)
        let slots: &[(u32, u32, &[usize])] = &[
            (0, 1, &[0, 28]),
            (0, 3, &[0, 28]),
            (0, 4, &[0, 28]),
            (0, 6, &[0]),
            (1, 0, &[0, 29]),
            (2, 0, &[0, 29]),
            (3, 0, &[1, 29]),
        ];
        for &(i3, n3, starts) in slots {
            for &start in starts {
                for &e in edges {
                    for _ in 0..400 {
                        rnd(&mut msg);
                        kind(&mut msg, i3, n3);
                        put(&mut msg, start, 28, u64::from(e));
                        check(&msg);
                        // the other call a hash, so a CQ here meets the refusal
                        if starts.len() == 2 && start == starts[0] {
                            put(&mut msg, starts[1], 28, u64::from(NTOKENS + 77));
                            check(&msg);
                        }
                    }
                }
            }
        }
        // a standard message from a CQ, with each of the report codes around the grids' end, R and not
        for i3 in [1u32, 2] {
            for &e in &[2u32, 3, 1003] {
                for extra in 0..8u32 {
                    for ir in 0..2u64 {
                        rnd(&mut msg);
                        kind(&mut msg, i3, 0);
                        put(&mut msg, 0, 28, u64::from(e));
                        put(&mut msg, 58, 1, ir);
                        put(&mut msg, 59, 15, u64::from(MAX_GRID4 - 2 + extra));
                        check(&msg);
                    }
                }
            }
        }
        // type 4's 58-bit call spelling a CQ (base 38, `C38`)
        let n58 = |text: &[u8; 11]| {
            text.iter().fold(0u64, |a, &c| {
                a * 38 + C38.iter().position(|&x| x == c).unwrap() as u64
            })
        };
        for text in [
            b"         CQ",
            b"     CQ ABC",
            b"CQ        A",
            b"        CQA",
            b"         Q ",
            b"    K1ABC  ",
        ] {
            for flip in 0..2 {
                for icq in 0..2 {
                    rnd(&mut msg);
                    kind(&mut msg, 4, 0);
                    put(&mut msg, 12, 58, n58(text));
                    put(&mut msg, 70, 1, flip);
                    put(&mut msg, 73, 1, icq);
                    check(&msg);
                }
            }
        }
        // free text of blanks, and one character
        for v in [0u128, 1, 42u128.pow(13), 42u128.pow(13) + 1] {
            kind(&mut msg, 0, 0);
            for k in 0..71 {
                msg[k] = ((v >> (70 - k)) & 1) as u8;
            }
            check(&msg);
        }
        assert!(ok > n / 4 && ok < n, "{ok} of {n} unpack");
    }

    use super::*;

    #[test]
    fn plausible_callsign_accepts_real_calls() {
        // Standard 2-char letter+letter prefixes — most real amateur calls.
        for c in [
            "W1AW", "JA1XYZ", "DL3DB", "EA6VQ", "HB9CQK", "F5RXL", "G3WDG", "VK6ABC", "K1JT",
            "N1PJT", "JL1NIE", "WM3PEN",
        ] {
            assert!(is_plausible_callsign(c), "should accept {c}");
        }
        // Letter+digit prefix (ITU-allocated): A2 (Botswana), V5 (Namibia),
        // S5 (Slovenia), T7 (San Marino).
        for c in ["A22ZZ", "V51AAA", "S55BC", "T77QQ"] {
            assert!(is_plausible_callsign(c), "should accept {c}");
        }
        // Digit+letter prefix: 3D2, 4X, 5B, 9V — all real.
        for c in ["3D2RA", "4X4ABC", "5B4XYZ", "9V1ABC"] {
            assert!(is_plausible_callsign(c), "should accept {c}");
        }
        // Compound / portable
        for c in ["JA1XYZ/P", "JA1XYZ/QRP", "F/JA1XYZ", "KH6/N1ABC"] {
            assert!(is_plausible_callsign(c), "should accept {c}");
        }
    }

    /// The 13 callsigns of 100 303 spotted on PSK Reporter in FT4/FT8 since
    /// 2024-06-20 that the prefix allowlist refused (#612): special-event
    /// stations of Greece (J4), Argentina (L2…L8), Russia (U1) and Ukraine
    /// (U5). `A5A` (Bhutan), `T6A` and `P5A` are the 3-character shape #611
    /// rescued.
    #[test]
    fn plausible_callsign_accepts_special_event_stations() {
        for c in [
            "J42A", "J45P", "J48FT", "J43POTA", "L22D", "L26M", "L65D", "L71D", "L75D", "L77C",
            "L80M", "U1BD", "U5WAR", "A5A", "T6A", "P5A",
        ] {
            assert!(is_plausible_callsign(c), "should accept {c}");
        }
        let a5a = pack77_type1("A5A", "JE1MGE", "PM96").expect("pack A5A message");
        assert!(
            is_plausible_payload(&a5a),
            "A5A pileup message should pass the plausibility filter"
        );
    }

    /// What the grammar still refuses: not a callsign at all.
    #[test]
    fn plausible_callsign_rejects_what_is_not_a_callsign() {
        for c in [
            "",
            "A",
            "123",
            "ABC",
            "CQ",
            "W1AW/",
            "/P",
            "A/B/C",
            "W1ABCDEFG",
        ] {
            assert!(!is_plausible_callsign(c), "should reject {c:?}");
        }
        // A compound needs a callsign on one side; two modifiers are not one.
        assert!(!is_plausible_callsign("P/QRP"));
    }

    /// Regression: `n28` in the extended CQ-XXXX region (3..NTOKENS) could
    /// panic with an out-of-bounds C4 access. AP-decoded garbage codewords
    /// can land there; unpack28 must degrade gracefully.
    #[test]
    fn unpack28_does_not_panic_for_extended_range() {
        for n28 in [1003u32, 532443, 532444, 1_000_000, NTOKENS - 1] {
            let _ = unpack28(n28);
        }
    }

    /// Unpack a hex string (20 hex chars = 10 bytes) into a [u8; 77] bit array.
    fn hex_to_msg77(hex: &str) -> [u8; 77] {
        assert_eq!(hex.len(), 20, "need exactly 20 hex chars (10 bytes)");
        let bytes: Vec<u8> = (0..10)
            .map(|i| u8::from_str_radix(&hex[2 * i..2 * i + 2], 16).unwrap())
            .collect();
        let mut msg = [0u8; 77];
        for (j, bit) in msg.iter_mut().enumerate() {
            *bit = (bytes[j / 8] >> (7 - j % 8)) & 1;
        }
        msg
    }

    #[test]
    fn decode_cq_r7iw_ln35() {
        // From 191111_110200.wav @ 1290.6 Hz (errors=1, BP)
        let msg = hex_to_msg77("0000002059654a94a3c8");
        let text = unpack77(&msg).expect("should decode");
        assert_eq!(text, "CQ R7IW LN35");
    }

    #[test]
    fn decode_cq_dx_r6wa_ln32() {
        // From 191111_110200.wav @ 2096.9 Hz (errors=0, BP)
        let msg = hex_to_msg77("000046f059519f14a308");
        let text = unpack77(&msg).expect("should decode");
        assert_eq!(text, "CQ DX R6WA LN32");
    }

    #[test]
    fn silence_bits_returns_none_or_empty() {
        let msg = [0u8; 77];
        // i3=0, n3=0 → free text, but all-zero = all-spaces → empty → None
        assert!(unpack77(&msg).is_none());
    }

    #[test]
    fn pack28_roundtrip() {
        // Standard callsigns
        for call in &["JQ1QSO", "3Y0Z", "R7IW", "JA1ABC", "W1AW", "VK2RG"] {
            let n = pack28(call).unwrap_or_else(|| panic!("pack28 failed for {call}"));
            let decoded = unpack28(n).expect("unpacks");
            assert_eq!(
                decoded,
                call.trim(),
                "roundtrip mismatch for {call}: got {decoded}"
            );
        }
        // Special tokens
        assert_eq!(pack28("CQ"), Some(2));
        assert_eq!(pack28("DE"), Some(0));
        assert_eq!(pack28("QRZ"), Some(1));

        // CQ with directional suffix — roundtrip
        for cq in &["CQ POTA", "CQ SOTA", "CQ DX", "CQ NA", "CQ EU"] {
            let n = pack28(cq).unwrap_or_else(|| panic!("pack28 failed for {cq}"));
            let decoded = unpack28(n).expect("unpacks");
            assert_eq!(decoded, *cq, "CQ suffix roundtrip mismatch for {cq}");
        }

        // CQ with numeric suffix
        let n = pack28("CQ 001").unwrap();
        assert_eq!(unpack28(n).as_deref(), Some("CQ 001"));
        let n = pack28("CQ 999").unwrap();
        assert_eq!(unpack28(n).as_deref(), Some("CQ 999"));
    }

    #[test]
    fn pack77_type1_roundtrip() {
        let msg = pack77_type1("CQ", "3Y0Z", "JD34").expect("pack failed");
        let text = unpack77(&msg).expect("unpack failed");
        assert_eq!(text, "CQ 3Y0Z JD34");

        let msg2 = pack77_type1("CQ", "JQ1QSO", "PM95").expect("pack failed");
        let text2 = unpack77(&msg2).expect("unpack failed");
        assert_eq!(text2, "CQ JQ1QSO PM95");
    }

    #[test]
    fn standard_callsign_valid() {
        assert!(is_standard_callsign("JA1ABC"));
        assert!(is_standard_callsign("3Y0Z"));
        assert!(is_standard_callsign("W1AW"));
        assert!(is_standard_callsign("VK2RG"));
        assert!(is_standard_callsign("R7IW"));
        assert!(is_standard_callsign("JQ1QSO"));
        assert!(is_standard_callsign("TA6CQ"));
        assert!(is_standard_callsign("JA1ABC/P"));
        assert!(is_standard_callsign("JM1VWQ/R"));
    }

    #[test]
    fn standard_callsign_invalid() {
        assert!(!is_standard_callsign("NFW/0811"));
        assert!(!is_standard_callsign("791JLI"));
        assert!(!is_standard_callsign(""));
        assert!(!is_standard_callsign("ABCDEFG"));
        assert!(!is_standard_callsign("123"));
    }

    /// `stdcall_suffix` (v3.3.0-beta13): one trailing `/R` or `/P` is stripped, a `/` left means a compound call.
    #[test]
    fn a_slash_left_after_the_suffix_is_nonstandard() {
        for c in ["K1ABC/R", "K1ABC/P", "JA1ABC/P"] {
            assert!(is_standard_callsign(c), "{c}");
        }
        for c in [
            "PJ4/K1ABC",
            "PJ4/K1ABC/P",
            "K1ABC/R/P",
            "K1ABC/QRP/R",
            "K1ABC/QRP",
        ] {
            assert!(!is_standard_callsign(c), "{c}");
        }
    }

    #[test]
    fn standard_callsign_edge_cases() {
        assert!(is_standard_callsign("SY2XHO")); // SY prefix (Greece)
        assert!(is_standard_callsign("8I9NIH")); // 8I prefix
    }

    #[test]
    fn valid_callsign_standard() {
        // Standard pack28 format
        assert!(is_valid_callsign("JA1ABC"));
        assert!(is_valid_callsign("3Y0Z"));
        assert!(is_valid_callsign("W1AW"));
        assert!(is_valid_callsign("W1AW/P"));
        assert!(is_valid_callsign("JM1VWQ/R"));
        assert!(is_valid_callsign("W1A")); // 1x1 special event
    }

    #[test]
    fn valid_callsign_nonstandard() {
        // Type 4: CEPT, area indicators, long prefixes
        assert!(is_valid_callsign("JL1NIE/1")); // area indicator
        assert!(is_valid_callsign("JL1NIE/P")); // portable (also standard)
        assert!(is_valid_callsign("F/JA1ABC")); // CEPT prefix
        assert!(is_valid_callsign("ZS6/JA1ABC")); // country/call
        assert!(is_valid_callsign("JR9ECD/P")); // portable
        assert!(is_valid_callsign("3DA0WPX")); // 7-char call (3-char prefix)
        assert!(is_valid_callsign("JA1ABC/QRP")); // QRP modifier
    }

    #[test]
    fn valid_callsign_rejected() {
        assert!(!is_valid_callsign("NFW/0811")); // no valid base call on either side
        assert!(!is_valid_callsign("ABCDEF")); // no digit
        assert!(!is_valid_callsign(""));
        assert!(!is_valid_callsign("A")); // too short
        assert!(!is_valid_callsign("HELLO+WORLD")); // non-C38 characters
        assert!(!is_valid_callsign("123")); // no letter suffix
        assert!(!is_valid_callsign("//////")); // nonsense
    }

    /// Every shape a callsign *field* can legitimately hold.
    ///
    /// These used to be whole-message strings run through a token
    /// loop, which had to guess which tokens were callsigns — and got
    /// it wrong for three message types. `Wsjt77Fields::callsigns`
    /// yields the fields, so the question is per field, which is the
    /// question that was always being asked.
    #[test]
    fn plausible_call_accepts_every_shape_a_field_can_hold() {
        // Token codes and the directed-CQ range, which `unpack28`
        // renders as words rather than callsigns.
        for f in [
            "CQ", "DE", "QRZ", "CQ DX", "CQ POTA", "CQ NA", "CQ SOTA", "CQ 123",
        ] {
            assert!(is_plausible_call(f), "{f} is a token, not a callsign");
        }
        // Hashes, resolved and not.
        for f in ["<...>", "<JA1ABC>", "<KH1/KH7Z>", "<G4ABC/P>"] {
            assert!(is_plausible_call(f), "{f} is a hash");
        }
        // Ordinary calls, compound calls, and CEPT prefixes.
        for f in [
            "JA1ABC", "3Y0Z", "R6WA", "ZS6S", "W1AW", "JR1UJX/P", "JH4IUV/P", "JL1NIE/1",
            "F/JA1ABC", "JR9ECD/P", "K1ABC", "W9XYZ",
        ] {
            assert!(is_plausible_call(f), "{f} is a real callsign");
        }
    }

    /// The other half: fields that are not callsigns. The last two are CRC
    /// survivors observed on `qso3_busy.wav`. A third, `G47OXF`, was refused
    /// by the prefix allowlist (`G4` is not a prefix) until #612 removed it:
    /// the grammar accepts it, and nothing in today's pipeline decodes it any
    /// more (`qso3_busy` is unchanged with the allowlist off, at every request
    /// shape, `.sic_early()` included).
    #[test]
    fn plausible_call_rejects_what_no_allocation_produces() {
        for f in ["", "NFW/0811", "ABCDEF", "GHIJKL", "294TOW/R", "HVA1DPFV3L"] {
            assert!(!is_plausible_call(f), "{f:?} must be refused");
        }
    }

    /// `/P` and `/R` ride as the ipa/ipb flag; any `/P` makes it i3=2
    /// (`packjt77.f90:1176-1193`). A portable activator's whole
    /// exchange depends on this — `pack77` used to refuse every one.
    #[test]
    fn pack77_suffixed_calls_set_the_flag_and_i3() {
        let i3 = |m: &[u8; 77]| read_bits(m, 74, 3);
        for (c1, c2, rpt, want_i3, ipa, ipb) in [
            ("CQ SOTA", "JL1NIE/P", "PM95", 2, 0, 1),
            ("W1AW", "JL1NIE/P", "-07", 2, 0, 1),
            ("JL1NIE/P", "W1AW", "R-12", 2, 1, 0),
            ("W1AW", "JL1NIE/P", "RR73", 2, 0, 1),
            ("G4ABC/P", "PA3XYZ/P", "JO22", 2, 1, 1),
            ("W9XYZ/R", "K1ABC", "FN42", 1, 1, 0),
            ("CQ", "K1ABC/R", "FN42", 1, 0, 1),
            ("W1AW", "JL1NIE", "-07", 1, 0, 0),
        ] {
            let m = pack77(c1, c2, rpt).unwrap_or_else(|| panic!("{c1} {c2} {rpt}"));
            assert_eq!(
                (i3(&m), m[28], m[57]),
                (want_i3, ipa, ipb),
                "{c1} {c2} {rpt}"
            );
            assert_eq!(unpack77(&m).unwrap(), format!("{c1} {c2} {rpt}"));
        }
        // A suffix on a call too short to be a standard one is not a /P.
        assert_eq!(pack77("K1/P", "W9XYZ", "FN42"), None);
    }

    #[test]
    fn pack77_type4_roundtrip() {
        // CQ with non-standard callsign
        let msg = pack77_type4("PJ4/K1ABC", "", "", true).expect("pack failed");
        let text = unpack77(&msg).expect("unpack failed");
        assert_eq!(text, "CQ PJ4/K1ABC");

        // Non-standard + hashed, no report
        let msg = pack77_type4("JL1NIE/1", "JA1ABC", "", false).expect("pack failed");
        let text = unpack77(&msg).expect("unpack failed");
        assert!(
            text.contains("JL1NIE/1"),
            "should contain non-std call: {text}"
        );
        assert!(
            text.contains("<...>"),
            "should contain hash placeholder: {text}"
        );

        // Non-standard + hashed, with 73
        let msg = pack77_type4("JR9ECD/P", "W1AW", "73", false).expect("pack failed");
        let text = unpack77(&msg).expect("unpack failed");
        assert!(text.contains("JR9ECD/P"), "got: {text}");
        assert!(text.contains("73"), "got: {text}");

        // F/JA1ABC (CEPT)
        let msg = pack77_type4("F/JA1ABC", "W1AW", "RR73", false).expect("pack failed");
        let text = unpack77(&msg).expect("unpack failed");
        assert!(text.contains("F/JA1ABC"), "got: {text}");
        assert!(text.contains("RR73"), "got: {text}");
    }

    #[test]
    fn type4_hash_register_then_resolve() {
        // Simulate the real flow: pack Type 4 → register std_call in hash table
        // → unpack with hash table → hashed callsign should resolve.
        let mut ht = CallsignHashTable::new();
        ht.insert("JA1ABC");

        // pack: JL1NIE/1 (non-std) + JA1ABC (std, will be 12-bit hashed)
        let msg = pack77_type4("JL1NIE/1", "JA1ABC", "", false).expect("pack failed");

        // unpack WITHOUT hash table → shows <...>
        let text_no_ht = unpack77(&msg).expect("unpack failed");
        assert!(
            text_no_ht.contains("<...>"),
            "without hash table: {text_no_ht}"
        );
        assert!(
            text_no_ht.contains("JL1NIE/1"),
            "without hash table: {text_no_ht}"
        );

        // unpack WITH hash table → resolves <JA1ABC>
        let text_ht = unpack77_with_hash(&msg, &ht).expect("unpack failed");
        assert!(
            text_ht.contains("<JA1ABC>"),
            "with hash table should resolve: {text_ht}"
        );
        assert!(text_ht.contains("JL1NIE/1"), "with hash table: {text_ht}");

        // Verify the resolved message passes plausibility
        assert!(
            is_plausible_payload_with_hash(&msg, &ht),
            "resolved message should be plausible: {text_ht}"
        );
    }

    #[test]
    fn pack77_type4_cq_with_pack77() {
        // pack77 should work with CQ + non-standard callsign that doesn't pack via pack28
        // This test ensures the Type 4 path produces valid messages
        let msg = pack77_type4("JL1NIE/1", "", "", true).expect("pack failed");
        let text = unpack77(&msg).expect("unpack failed");
        assert_eq!(text, "CQ JL1NIE/1");

        // Verify it passes plausibility
        assert!(is_plausible_payload(&msg));
    }

    #[test]
    fn pack77_free_text_roundtrip() {
        // SOTA references
        let msg = pack77_free_text("JA/TK-001").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "JA/TK-001");

        // POTA references
        let msg = pack77_free_text("JP-1001").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "JP-1001");

        // JCC number
        let msg = pack77_free_text("JCC 100110").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "JCC 100110");

        // Max length (13 chars)
        let msg = pack77_free_text("HELLO FT8 WLD").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "HELLO FT8 WLD");

        // Invalid: too long
        assert!(pack77_free_text("ABCDEFGHIJKLMN").is_none()); // 14 chars

        // Invalid: non-FREE_TEXT character
        assert!(pack77_free_text("HELLO!").is_none()); // '!' not in alphabet
    }

    #[test]
    fn pack77_report_roundtrip() {
        // Grid
        let msg = pack77("CQ", "JA1ABC", "PM95").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "CQ JA1ABC PM95");

        // dB report
        let msg = pack77("JA1ABC", "3Y0Z", "-12").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "JA1ABC 3Y0Z -12");

        let msg = pack77("JA1ABC", "3Y0Z", "+05").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "JA1ABC 3Y0Z +05");

        // R-report
        let msg = pack77("3Y0Z", "JA1ABC", "R-12").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "3Y0Z JA1ABC R-12");

        // RRR / RR73 / 73
        let msg = pack77("JA1ABC", "3Y0Z", "RRR").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "JA1ABC 3Y0Z RRR");

        let msg = pack77("JA1ABC", "3Y0Z", "RR73").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "JA1ABC 3Y0Z RR73");

        let msg = pack77("3Y0Z", "JA1ABC", "73").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "3Y0Z JA1ABC 73");

        // Empty report
        let msg = pack77("JA1ABC", "3Y0Z", "").unwrap();
        assert_eq!(unpack77(&msg).unwrap(), "JA1ABC 3Y0Z");
    }
    /// One bit per byte, MSB first — the layout `read_bits` reads.
    fn bits77(spec: &[(usize, usize, u32)]) -> [u8; 77] {
        let mut m = [0u8; 77];
        for &(start, len, v) in spec {
            for i in 0..len {
                m[start + i] = ((v >> (len - 1 - i)) & 1) as u8;
            }
        }
        m
    }

    /// A real callsign token, safely past the hash range.
    fn call28() -> u32 {
        pack28("JA1ABC").expect("JA1ABC packs")
    }

    /// `packjt77.f90:318,320` — a DXpedition callsign field in the
    /// `DE`/`QRZ`/`CQ` token range is not a message.
    ///
    /// These pin that the port *fires*. Tier B proves it costs no
    /// golden decode; without these, a check that silently never ran
    /// would look exactly the same.
    #[test]
    fn dxpedition_rejects_a_token_in_a_callsign_field() {
        let good = bits77(&[
            (0, 28, call28()),
            (28, 28, call28()),
            (66, 5, 20),
            (71, 3, 1),
        ]);
        assert!(unpack77(&good).is_some(), "control must decode");
        for (name, a, b) in [
            ("DE", 0, call28()),
            ("QRZ", 1, call28()),
            ("CQ", 2, call28()),
        ] {
            let m = bits77(&[(0, 28, a), (28, 28, b), (66, 5, 20), (71, 3, 1)]);
            assert!(
                unpack77(&m).is_none(),
                "DXpedition call1 = {name} must be refused"
            );
        }
        let m = bits77(&[(0, 28, call28()), (28, 28, 2), (66, 5, 20), (71, 3, 1)]);
        assert!(
            unpack77(&m).is_none(),
            "DXpedition call2 = CQ must be refused"
        );
    }

    /// `packjt77.f90:343,345` — the same two checks for ARRL Field Day.
    #[test]
    fn field_day_rejects_a_token_in_a_callsign_field() {
        for n3 in [3u32, 4] {
            // `isec = 11` ("EMA") — any value in `1..=86` will do, but
            // it can no longer be left at 0: `packjt77.f90:338` refuses
            // that, so the control needs a real section.
            let good = bits77(&[
                (0, 28, call28()),
                (28, 28, call28()),
                (64, 7, 11),
                (71, 3, n3),
            ]);
            assert!(unpack77(&good).is_some(), "control must decode (n3={n3})");
            let m = bits77(&[(0, 28, 0), (28, 28, call28()), (64, 7, 11), (71, 3, n3)]);
            assert!(
                unpack77(&m).is_none(),
                "Field Day call1 = DE must be refused"
            );
        }
    }

    /// `packjt77.f90:337-357` — the Field Day body, which was a bare
    /// `[FD]` marker until the exchange fields were ported.
    #[test]
    fn field_day_decodes_the_exchange() {
        let call = pack28("JA1ABC").expect("JA1ABC packs");
        let dx = pack28("3Y0Z").expect("3Y0Z packs");
        // n3=3, R=0, intx=5 (=> ntx 6), class=0 ('A'), isec=11 ("EMA").
        let m = bits77(&[
            (0, 28, call),
            (28, 28, dx),
            (57, 4, 5),
            (61, 3, 0),
            (64, 7, 11),
            (71, 3, 3),
        ]);
        assert_eq!(unpack77(&m).as_deref(), Some("JA1ABC 3Y0Z 6A EMA"));

        // n3=4 is the same layout with +16 transmitters; R=1 inserts the
        // acknowledgement, class=7 is 'H', isec=84 is the "DX" catch-all.
        let m = bits77(&[
            (0, 28, call),
            (28, 28, dx),
            (56, 1, 1),
            (57, 4, 15),
            (61, 3, 7),
            (64, 7, 84),
            (71, 3, 4),
        ]);
        assert_eq!(unpack77(&m).as_deref(), Some("JA1ABC 3Y0Z R 32H DX"));
    }

    /// Inverse of [`to_grid6`] for the tests above.
    fn grid6_index(g: &str) -> u32 {
        let b = g.as_bytes();
        let j = |i: usize, base: u8| (b[i] - base) as u32;
        j(0, b'A') * 18 * 10 * 10 * 24 * 24
            + j(1, b'A') * 10 * 10 * 24 * 24
            + j(2, b'0') * 10 * 24 * 24
            + j(3, b'0') * 24 * 24
            + j(4, b'A') * 24
            + j(5, b'A')
    }

    /// `packjt77.f90:593-610` — the EU VHF contest message, which the
    /// outer `match` used to drop through `_ => None`.
    #[test]
    fn eu_vhf_contest_decodes_the_exchange() {
        // irpt=7 => nrs 59, iserial=3, grid "IO91NP", R set.
        let igrid6 = grid6_index("IO91NP");
        let m = bits77(&[
            (0, 12, 0x123),
            (12, 22, 0x2_3456),
            (34, 1, 1),
            (35, 3, 7),
            (38, 11, 3),
            (49, 25, igrid6),
            (74, 3, 5),
        ]);
        assert_eq!(unpack77(&m).as_deref(), Some("<...> <...> R 590003 IO91NP"));

        // `ir = 0` drops the acknowledgement; irpt=0 is RS(T) 52.
        let m = bits77(&[(35, 3, 0), (38, 11, 2047), (49, 25, igrid6), (74, 3, 5)]);
        assert_eq!(unpack77(&m).as_deref(), Some("<...> <...> 522047 IO91NP"));
    }

    /// End-to-end: a Type-5 frame whose hashes are in the table
    /// resolves to real callsigns and survives the phantom filter,
    /// which is the whole basis on which the type is accepted.
    #[test]
    fn eu_vhf_contest_resolves_hashes_from_the_table() {
        use crate::msg::hash_table::ihashcall;
        let mut ht = CallsignHashTable::new();
        ht.insert("PA3XYZ");
        let m = bits77(&[
            (0, 12, ihashcall("PA3XYZ", 12)),
            (12, 22, 0x2_3456),
            (34, 1, 1),
            (35, 3, 7),
            (38, 11, 3),
            (49, 25, grid6_index("IO91NP")),
            (74, 3, 5),
        ]);
        let text = unpack77_with_hash(&m, &ht).expect("type 5 unpacks");
        assert_eq!(text, "<PA3XYZ> <...> R 590003 IO91NP");
        assert!(
            is_plausible_payload_with_hash(&m, &ht),
            "a resolved hash is what makes it plausible: {text}"
        );
        // Without the table the same bits are indistinguishable from a
        // CRC survivor.
        let blind = unpack77(&m).expect("type 5 unpacks");
        assert_eq!(blind, "<...> <...> R 590003 IO91NP");
        assert!(!is_plausible_payload(&m));
    }

    /// `packjt77.f90:599` — the 25-bit grid field has 18_662_400 valid
    /// codes, so 44 % of it names no square and is refused.
    #[test]
    fn eu_vhf_contest_rejects_an_out_of_range_grid() {
        let g = |igrid6: u32| bits77(&[(49, 25, igrid6), (74, 3, 5)]);
        assert!(unpack77(&g(18_662_399)).is_some(), "last valid code");
        assert!(unpack77(&g(18_662_400)).is_none(), "one past the table");
        assert!(unpack77(&g(33_554_431)).is_none(), "top of the field");
    }

    /// Both of this type's callsigns are hashes, so the only evidence a
    /// message carries is whether they resolve. An unresolved pair is
    /// indistinguishable from a CRC survivor and must not pass.
    #[test]
    fn eu_vhf_contest_needs_a_resolved_hash() {
        let eu = |c1: &str, c2: &str| Wsjt77Fields::EuVhfContest {
            call1: c1.to_string(),
            call2: c2.to_string(),
            ack: true,
            exchange: "590003".to_string(),
            grid6: "IO91NP".to_string(),
        };
        assert!(!eu(UNRESOLVED_HASH, UNRESOLVED_HASH).is_plausible());
        assert!(eu("<PA3XYZ>", UNRESOLVED_HASH).is_plausible());
        assert!(eu(UNRESOLVED_HASH, "<G4ABC/P>").is_plausible());
        // The exchange and grid need no check here: `irpt` is 3 bits so
        // the RS(T) is always 52..=59, the serial is an 11-bit field,
        // and `to_grid6` already refused 44 % of the grid field during
        // unpacking. Re-testing them was what the text rule did.
    }

    /// The DXpedition body was already ported; what was missing was
    /// anyone looking at it. The verdict of the day short-circuited on
    /// the literal `RR73;` in the rendered string, so both callsign
    /// fields went unchecked.
    #[test]
    fn dxpedition_is_judged_on_its_callsigns() {
        let dx = |c1: &str, c2: &str, c3: &str| Wsjt77Fields::DxPedition {
            call1: c1.to_string(),
            call2: c2.to_string(),
            call3: c3.to_string(),
            report: "-11".to_string(),
        };
        assert!(dx("K1ABC", "W9XYZ", "<KH1/KH7Z>").is_plausible());
        assert!(dx("K1ABC", "W9XYZ", UNRESOLVED_HASH).is_plausible());
        assert!(!dx("NFW/0811", "W9XYZ", UNRESOLVED_HASH).is_plausible());
        assert!(!dx("K1ABC", "NFW/0811", UNRESOLVED_HASH).is_plausible());
    }

    /// `packjt77.f90:616` — a CQ names no station, so the station field
    /// cannot be a hash. Upstream tests the assembled message's first
    /// four characters; this crate did too, and the RTTY Roundup's
    /// optional `TU; ` prefix shifted the message far enough to defeat
    /// it. Asking the callsign *fields* has no such blind spot.
    #[test]
    fn a_cq_to_a_hash_is_refused_even_behind_a_prefix() {
        // i3=3, itu=1 (the `TU; ` prefix), call1 = the CQ token,
        // call2 = a 28-bit value inside the 22-bit hash range, and an
        // exchange that is otherwise valid.
        let hashed = NTOKENS + 1;
        let m = bits77(&[
            (0, 1, 1),
            (1, 28, 2),
            (29, 28, hashed),
            (58, 3, 7),
            (61, 13, 8005),
            (74, 3, 3),
        ]);
        assert_eq!(
            unpack77(&m),
            None,
            "a `TU; CQ <...>` message must be refused"
        );

        // Same message without the prefix, to show the refusal is
        // about the fields rather than about `TU;`.
        let m = bits77(&[
            (1, 28, 2),
            (29, 28, hashed),
            (58, 3, 7),
            (61, 13, 8005),
            (74, 3, 3),
        ]);
        assert_eq!(unpack77(&m), None);
    }

    /// `packjt77.f90:532-551` — the RTTY Roundup exchange is built only
    /// inside the `imult` (8001..=8171) and `nserial` (1..=7999) range
    /// arms. 22 of the 8192 codes fall outside both; upstream leaves
    /// the message blank there, and this refuses it.
    #[test]
    fn rtty_roundup_refuses_an_out_of_range_exchange() {
        let rr = |nexch: u32| {
            bits77(&[
                (1, 28, call28()),
                (29, 28, call28()),
                (61, 13, nexch),
                (74, 3, 3),
            ])
        };
        for nexch in [0, 8000, 8172, 8191] {
            assert!(
                unpack77(&rr(nexch)).is_none(),
                "nexch = {nexch} is unusable"
            );
        }
        for nexch in [1, 7999, 8001, 8171] {
            assert!(
                unpack77(&rr(nexch)).is_some(),
                "nexch = {nexch} is in range"
            );
        }
    }

    /// `packjt77.f90:338` — `isec` indexes an 86-entry table from a
    /// 7-bit field, so 42 of its 128 codes name no ARRL section. This
    /// was the last unported check of the four the type carries.
    #[test]
    fn field_day_rejects_an_out_of_range_section() {
        let fd = |isec: u32| {
            bits77(&[
                (0, 28, call28()),
                (28, 28, call28()),
                (64, 7, isec),
                (71, 3, 3),
            ])
        };
        assert!(unpack77(&fd(0)).is_none(), "isec = 0 is below the table");
        assert!(unpack77(&fd(1)).is_some(), "isec = 1 is \"AB\"");
        assert!(unpack77(&fd(86)).is_some(), "isec = 86 is \"NB\"");
        for isec in 87..128 {
            assert!(
                unpack77(&fd(isec)).is_none(),
                "isec = {isec} names no section"
            );
        }
    }

    /// The Field Day exchange has to survive
    /// [`Wsjt77Fields::is_plausible`] now that it no longer carries a
    /// `[FD]` marker to short-circuit on — and a garbage callsign in
    /// it has to not.
    #[test]
    fn field_day_is_judged_on_its_callsigns() {
        let fd = |c1: &str, c2: &str| Wsjt77Fields::FieldDay {
            call1: c1.to_string(),
            call2: c2.to_string(),
            ack: false,
            transmitters: 6,
            class: 'A',
            section: "EMA",
        };
        assert!(fd("JA1ABC", "3Y0Z").is_plausible());
        assert!(fd(UNRESOLVED_HASH, "3Y0Z").is_plausible());
        // Same shape, but the first token is not a plausible callsign:
        // the old marker path returned `true` without looking.
        assert!(!fd("NFW/0811", "3Y0Z").is_plausible());
        // Right shape, wrong section / class / count.
        // `ZZZ` / `6J` / `33A` used to be tested here. They are now
        // unrepresentable: `section` comes from the 86-entry table,
        // `class` from `b'A' + nclass` over 3 bits, and `transmitters`
        // from a 4-bit field plus the n3=4 offset. The text rule was
        // re-checking ranges `unpack77` had already enforced.
    }

    #[test]
    fn r_grid_packs_with_ir_set() {
        let bits = pack77("K1ABC", "W9XYZ", "R EN37").unwrap();
        assert_eq!(unpack77(&bits).as_deref(), Some("K1ABC W9XYZ R EN37"));
        assert_eq!(bits[58], 1, "ir");
        let plain = pack77("K1ABC", "W9XYZ", "EN37").unwrap();
        assert_eq!(bits[59..74], plain[59..74]);
    }

    /// `test_packjt77_protocol_vectors.f90` (v3.3.0-beta4, 58c7a522f / 2c1b22b6c):
    /// `W1AW K1ABC RR73` packs with ir=0, igrid4=32403, i3=1; unpack renders both
    /// 32403 and the grid 32373 as `RR73`.
    #[test]
    fn rr73_packs_as_acknowledgment_and_both_values_unpack() {
        let want = "00001011111111101010110100010000010011011110111100011010100111111010010011001";
        let got: String = pack77("W1AW", "K1ABC", "RR73")
            .unwrap()
            .iter()
            .map(|&b| if b == 1 { '1' } else { '0' })
            .collect();
        assert_eq!(got, want);
        // PACK77_TYPE1_RR73_TAIL: bits 59:77 = ir 0, 32403, i3 1.
        assert_eq!(&got[58..], "0111111010010011001");
        // Type 2 (/P) follows the same function.
        let p = pack77("W1AW/P", "K1ABC", "RR73").unwrap();
        assert_eq!(p[58], 0);
        assert_eq!(p[59..74].iter().fold(0u32, |a, &b| a * 2 + b as u32), 32403);
        assert_eq!(unpack77(&p).as_deref(), Some("W1AW/P K1ABC RR73"));
        // A CQ keeps the grid test first: `CQ K1ABC RR73` is the grid RR73.
        let cq = pack77("CQ", "K1ABC", "RR73").unwrap();
        assert_eq!(
            cq[59..74].iter().fold(0u32, |a, &b| a * 2 + b as u32),
            32373
        );
        // Unpack accepts both.
        let mut grid_form = pack77("W1AW", "K1ABC", "RR73").unwrap();
        for (i, bit) in grid_form[59..74].iter_mut().enumerate() {
            *bit = ((32373u32 >> (14 - i)) & 1) as u8;
        }
        assert_eq!(unpack77(&grid_form).as_deref(), Some("W1AW K1ABC RR73"));
        assert_eq!(
            unpack77(&pack77("W1AW", "K1ABC", "RR73").unwrap()).as_deref(),
            Some("W1AW K1ABC RR73")
        );
    }

    /// The 15-bit grid/report field `pack77` writes, against what WSJT-X puts on
    /// the air: each value is the field of `ft8sim` (3.2.0-rc1) transmitting that
    /// message, decoded (#464), except `RR73`, which follows v3.3.0-beta3
    /// (58c7a522f): the acknowledgment `MAXGRID4 + 3`, no longer the grid RR73.
    /// -50..-31 dB reports wrap by 101; this crate had a -35..-31 collision with
    /// the bare / RRR / RR73 / 73 values.
    #[test]
    fn report_field_matches_wsjtx() {
        let g15 = |m: &[u8; 77]| m[59..74].iter().fold(0u32, |a, &b| a * 2 + b as u32);
        for (report, field, ir) in [
            ("RR73", 32403, 0),
            ("RRR", 32402, 0),
            ("73", 32404, 0),
            ("", 32401, 0),
            ("-33", 32503, 0),
            ("R-33", 32503, 1),
            ("-50", 32486, 0),
            ("-35", 32501, 0),
            ("-31", 32505, 0),
            ("+49", 32484, 0),
            ("EN37", 8537, 0),
        ] {
            let m = pack77("K1ABC", "W9XYZ", report).unwrap();
            assert_eq!(g15(&m), field, "{report}");
            assert_eq!(m[58], ir, "{report} ir");
            let text = unpack77(&m).unwrap();
            let want = if report.is_empty() {
                "K1ABC W9XYZ".to_string()
            } else {
                format!("K1ABC W9XYZ {report}")
            };
            assert_eq!(text, want);
        }
    }

    /// `packjt77.f90:494,509` — a CQ cannot acknowledge and cannot carry a report.
    #[test]
    fn cq_rejects_r_and_any_report() {
        const CQ: u32 = 2;
        let grid = pack_grid4("PM95").expect("PM95 packs");
        // Control: plain `CQ JA1ABC PM95`.
        let ok = bits77(&[(0, 28, CQ), (29, 28, call28()), (59, 15, grid), (74, 3, 1)]);
        assert_eq!(unpack77(&ok).as_deref(), Some("CQ JA1ABC PM95"));
        // `CQ ... R PM95` — ir = 1 on the grid path.
        let r = bits77(&[
            (0, 28, CQ),
            (29, 28, call28()),
            (58, 1, 1),
            (59, 15, grid),
            (74, 3, 1),
        ]);
        assert!(unpack77(&r).is_none(), "CQ with R must be refused");
        // Reports: irpt 2..4 are RRR / RR73 / 73, 5+ is a signal report.
        // irpt 1 (the bare form) stays legal.
        let bare = bits77(&[
            (0, 28, CQ),
            (29, 28, call28()),
            (59, 15, MAX_GRID4 + 1),
            (74, 3, 1),
        ]);
        assert_eq!(unpack77(&bare).as_deref(), Some("CQ JA1ABC"));
        for irpt in [2u32, 3, 4, 40] {
            let m = bits77(&[
                (0, 28, CQ),
                (29, 28, call28()),
                (59, 15, MAX_GRID4 + irpt),
                (74, 3, 1),
            ]);
            assert!(
                unpack77(&m).is_none(),
                "CQ with irpt={irpt} must be refused"
            );
        }
    }

    /// One valid message of **every type `unpack77` produces**, through
    /// the codec verdict.
    ///
    /// A filter that refuses a whole message type is not strict, it is
    /// broken: the type's traffic is lost outright, and no amount of
    /// phantom rejection pays for that. This is the inventory.
    ///
    /// It exists because ARRL RTTY Roundup was in exactly that state and
    /// nobody noticed — FT8 was the only protocol applying the filter,
    /// and the FT8 recordings this suite has carry no contest exchange.
    /// It surfaced the moment FT4 was wired up (issue #383 step 5):
    /// half of FT4's own golden recording is RTTY Roundup, it being a
    /// contest mode.
    #[test]
    fn every_message_type_survives_its_own_filter() {
        let call = pack28("JA1ABC").expect("packs");
        let dx = pack28("3Y0Z").expect("packs");
        let grid = pack_grid4("PM95").expect("packs");

        let mut cases: Vec<(&str, [u8; 77])> = alloc::vec![
            // 0.0 free text
            ("free text", pack77_free_text("HELLO WORLD").expect("packs")),
            // 0.1 DXpedition: n5 = 19 => report -8
            (
                "DXpedition",
                bits77(&[(0, 28, call), (28, 28, dx), (66, 5, 19), (71, 3, 1)]),
            ),
        ];
        // 0.3 ARRL Field Day
        cases.push((
            "Field Day",
            bits77(&[
                (0, 28, call),
                (28, 28, dx),
                (57, 4, 5),
                (64, 7, 11),
                (71, 3, 3),
            ]),
        ));
        // 0.5 telemetry
        cases.push((
            "telemetry",
            bits77(&[
                (0, 23, 0x12_3456),
                (23, 24, 0x78_9ABC),
                (47, 24, 0xDE_F012),
                (71, 3, 5),
            ]),
        ));
        // 0.6 WSPR type 1: CALL GRID4 DBM
        cases.push((
            "WSPR type 1",
            bits77(&[(0, 28, call), (28, 15, grid), (43, 5, 10), (71, 3, 6)]),
        ));
        // 1 standard, with a grid
        cases.push((
            "standard",
            bits77(&[(0, 28, call), (29, 28, dx), (58, 15, grid), (74, 3, 1)]),
        ));
        // 3 ARRL RTTY Roundup: irpt=7 => 599, nexch=8005 => a state
        cases.push((
            "RTTY Roundup",
            bits77(&[
                (1, 28, call),
                (29, 28, dx),
                (58, 3, 7),
                (61, 13, 8005),
                (74, 3, 3),
            ]),
        ));
        // 4 one nonstandard call + one hashed
        cases.push((
            "nonstandard call",
            pack77_type4("JL1NIE/1", "JA1ABC", "RR73", false).expect("packs"),
        ));
        // Type 5 carries two hashes and nothing else, so it is
        // plausible only once one of them resolves — see
        // `eu_vhf_contest_plausible`. Give it a table, as a real
        // receiver would have by the time the exchange arrives.
        let mut ht = CallsignHashTable::new();
        ht.insert("PA3XYZ");
        cases.push((
            "EU VHF contest",
            bits77(&[
                (0, 12, crate::msg::hash_table::ihashcall("PA3XYZ", 12)),
                (12, 22, 0x2_3456),
                (34, 1, 1),
                (35, 3, 7),
                (38, 11, 3),
                (49, 25, grid6_index("IO91NP")),
                (74, 3, 5),
            ]),
        ));

        let mut refused = Vec::new();
        for (name, m) in &cases {
            let text = unpack77_with_hash(m, &ht)
                .unwrap_or_else(|| panic!("{name} must unpack — fix the decoder, not the filter"));
            // The shipped verdict is `is_plausible_payload`, which
            // decodes once and asks `Wsjt77Fields::is_plausible`.
            if !is_plausible_payload_with_hash(m, &ht) {
                refused.push(alloc::format!("{name}: {text:?}"));
            }
        }
        assert!(
            refused.is_empty(),
            "the codec verdict refuses whole message types:\n  {}",
            refused.join("\n  ")
        );

        // And the one that legitimately depends on the table: without
        // it the EU VHF exchange names neither station, and is
        // indistinguishable from a CRC survivor. See
        // `is_plausible_payload_with_hash`.
        let eu = cases.last().expect("EU VHF case").1;
        assert!(
            !is_plausible_payload(&eu),
            "type 5 must stay refused while no table reaches the filter"
        );
    }

    /// How much of the phantom population each stage removes, and what
    /// a **per-mode** `(i3, n3)` pre-gate would add on top.
    ///
    /// A CRC false positive is a codeword the decoder converged on that
    /// is not the transmitted one, so its 77 information bits are
    /// effectively uniform — which makes uniform random payloads the
    /// right model for the population both `unpack77`'s per-type
    /// validity checks and the codec verdict exist to reject.
    ///
    /// The `(i3, n3)` breakdown is here because WSJT-X does **not**
    /// treat the acceptance surface as mode-independent, even though
    /// `unpack77` itself is shared:
    ///
    /// - `msk144decodeframe.f90:103` rejects `i3=0 & n3∈{1,3,4,>5}`,
    ///   `i3=3` and `i3>5` *before* calling `unpack77` — DXpedition,
    ///   ARRL Field Day, WSPR-type and RTTY Roundup exchanges, none of
    ///   which are ever sent on a meteor-scatter link. Ported as
    ///   `msk144::frame_decode::n3_i3_plausible`.
    /// - `ft8b.f90:510-511` rejects `i3>5`, `i3=0 & n3>6` and
    ///   `i3=0 & n3=2` — but every one of those is already refused by
    ///   `unpack77` itself (`packjt77.f90:613`, `:457`, `:330`), so it
    ///   removes nothing the shared layer had not already removed.
    /// - `ft4_decode.f90:432` and `fst4_decode.f90:489` gate on
    ///   nothing but the all-zero codeword.
    ///
    /// So the question this answers is: for a mode that transmits only
    /// a subset of the 77-bit message styles, how much of the surviving
    /// phantom population is reachable *only* through the styles it
    /// never sends?
    ///
    /// Run it against this commit and against the tree before the
    /// `unpack77` port to see what the port moved:
    ///
    /// ```sh
    /// cargo test -p mfsk-core --features full,internal-testing --release \
    ///     --lib phantom_survival -- --ignored --nocapture
    /// ```
    #[test]
    #[ignore = "diagnostic — phantom survival through unpack77 and the codec verdict"]
    fn phantom_survival_rates() {
        const N: usize = 2_000_000;
        // A deterministic LCG, so the number is comparable across
        // commits without a dev-dependency.
        let mut x: u64 = 0x2026_0920_0000_0001;
        let mut next_bit = || {
            x = x
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            ((x >> 33) & 1) as u8
        };

        /// `ft8b.f90:510-511`.
        fn ft8_gate(i3: u8, n3: u8) -> bool {
            !(i3 > 5 || (i3 == 0 && n3 > 6) || (i3 == 0 && n3 == 2))
        }
        /// `msk144decodeframe.f90:103`.
        fn msk144_gate(i3: u8, n3: u8) -> bool {
            !((i3 == 0 && (n3 == 1 || n3 == 3 || n3 == 4 || n3 > 5)) || i3 == 3 || i3 > 5)
        }
        /// FT4 / FST4: no `(i3, n3)` pre-gate at all.
        fn no_gate(_i3: u8, _n3: u8) -> bool {
            true
        }
        /// Named alias purely to keep `clippy::type_complexity` quiet
        /// at the array below.
        type Gate = fn(u8, u8) -> bool;
        let gates: [(&str, Gate); 3] = [
            ("none (FT4/FST4)", no_gate),
            ("ft8b.f90:510", ft8_gate),
            ("msk144decodeframe:103", msk144_gate),
        ];

        let (mut unpacked, mut plausible) = (0usize, 0usize);
        // Survivors of both stages, counted under each pre-gate.
        let mut survived_gated = [0usize; 3];
        // Per `(i3, n3)` cell, keyed `i3 * 8 + n3`. Only `i3 = 0`
        // varies in `n3` (every other type reuses those three bits as
        // payload), so the other rows are collapsed on print.
        let mut cell_unpacked = [0usize; 64];
        let mut cell_plausible = [0usize; 64];

        for _ in 0..N {
            let mut m = [0u8; 77];
            for b in m.iter_mut() {
                *b = next_bit();
            }
            let n3 = read_bits(&m, 71, 3) as u8;
            let i3 = read_bits(&m, 74, 3) as u8;
            if unpack77(&m).is_none() {
                continue;
            }
            unpacked += 1;
            let cell = (i3 as usize) * 8 + n3 as usize;
            cell_unpacked[cell] += 1;
            if !is_plausible_payload(&m) {
                continue;
            }
            plausible += 1;
            cell_plausible[cell] += 1;
            for (k, (_, gate)) in gates.iter().enumerate() {
                if gate(i3, n3) {
                    survived_gated[k] += 1;
                }
            }
        }

        let pct = |a: usize, b: usize| {
            if b == 0 {
                0.0
            } else {
                100.0 * a as f64 / b as f64
            }
        };
        println!("  random 77-bit payloads: {N}");
        println!(
            "  unpack77 accepts          {unpacked:>9}  ({:.3} % of payloads)",
            pct(unpacked, N)
        );
        println!(
            "  the codec verdict keeps   {plausible:>9}  ({:.3} % of those unpack77 accepted)",
            pct(plausible, unpacked)
        );
        println!(
            "  surviving both            {plausible:>9}  ({:.4} % of payloads)",
            pct(plausible, N)
        );

        println!("\n  what each mode's own (i3,n3) pre-gate removes from those survivors:");
        println!("  {:<24} {:>9} {:>9}", "pre-gate", "survive", "vs none");
        for (k, (name, _)) in gates.iter().enumerate() {
            println!(
                "  {name:<24} {:>9} {:>8.1} %",
                survived_gated[k],
                pct(survived_gated[k], survived_gated[0])
            );
        }

        // `n3` is only a type selector for `i3 = 0`; for every other
        // type those three bits carry payload, so that row is printed
        // once with `n3` collapsed rather than as eight meaningless
        // sub-rows.
        println!("\n  i3   n3   unpack77     kept   kept%   style");
        let row = |i3: u8, n3: Option<u8>, u: usize, p: usize, style: &str| {
            let n3s = match n3 {
                Some(v) => alloc::format!("{v}"),
                None => "*".into(),
            };
            println!(
                "  {i3:<4} {n3s:<4} {u:>8} {p:>8} {:>6.1}   {style}",
                pct(p, u)
            );
        };
        for n3 in 0u8..8 {
            let cell = n3 as usize;
            if cell_unpacked[cell] == 0 {
                continue;
            }
            let style = match n3 {
                0 => "free text",
                1 => "DXpedition",
                3 | 4 => "ARRL Field Day",
                5 => "telemetry",
                6 => "WSPR type 1/2/3",
                _ => "?",
            };
            row(
                0,
                Some(n3),
                cell_unpacked[cell],
                cell_plausible[cell],
                style,
            );
        }
        for i3 in 1u8..8 {
            let base = (i3 as usize) * 8;
            let u: usize = cell_unpacked[base..base + 8].iter().sum();
            if u == 0 {
                continue;
            }
            let p: usize = cell_plausible[base..base + 8].iter().sum();
            let style = match i3 {
                1 => "standard",
                2 => "EU VHF /P",
                3 => "ARRL RTTY Roundup",
                4 => "nonstandard call",
                5 => "EU VHF contest",
                _ => "?",
            };
            row(i3, None, u, p, style);
        }
    }

    /// The arm the `i3=4` message verdict uses for a call - `is_plausible_call` **or** `is_c58_special_call` - against JTDX's
    /// `ALLCALL7.TXT` (`$JTDX_ALLCALL7`; skips without it): the real callsigns of PSK Reporter that no standard 28-bit call
    /// carries are exactly the ones a message sends as `i3=4`. Prints what it refuses. `tests/callsign_acceptance.rs` has the
    /// public-API half (`is_plausible_call` alone).
    ///
    /// Measured 2026-11-26: of the 100 303 entries **225** are not standard calls, and the arm refuses **8** of them (3.6 %): `2EOJKH`,
    /// `2EOTFZ`, `2EOUNO` (a letter O for a zero), `ZZZZ`, `PA5T0N` (a zero for an O), and three that read as real special-event
    /// calls, `8J4Y70A`, `8J9J2BM`, `DL0E35Y`, whose prefix is four characters. A four-character prefix would take those (and
    /// `PA5T0N`) for +6 513 uniform-payload survivors (+1.0 %, `i3=4` +49 %): stage S1b, waiting for tier C's noise slots.
    #[test]
    fn the_nonstandard_arm_knows_the_callsigns_of_psk_reporter() {
        let Ok(path) = std::env::var("JTDX_ALLCALL7") else {
            std::eprintln!("skipping: JTDX_ALLCALL7 unset (JTDX's ALLCALL7.TXT)");
            return;
        };
        let text = std::fs::read_to_string(&path).unwrap();
        let calls: alloc::vec::Vec<&str> = text
            .lines()
            .filter(|l| !l.starts_with("//") && !l.trim().is_empty())
            .flat_map(|l| {
                l.split([',', ' ', '\t'])
                    .map(str::trim)
                    .filter(|t| !t.is_empty())
            })
            .collect();
        assert!(
            calls.len() > 100_000,
            "{} entries: not the list",
            calls.len()
        );
        // a call a type-1 message cannot carry goes out as i3=4
        let nonstd: alloc::vec::Vec<&&str> =
            calls.iter().filter(|c| !is_standard_callsign(c)).collect();
        let refused: alloc::vec::Vec<&&&str> = nonstd
            .iter()
            .filter(|c| !(is_plausible_call(c) || is_c58_special_call(c)))
            .collect();
        std::println!(
            "{} callsigns, {} not standard, {} refused by the i3=4 arm: {:?}",
            calls.len(),
            nonstd.len(),
            refused.len(),
            refused
        );
        assert!(
            refused.len() <= 8,
            "the i3=4 arm refuses {} of {} non-standard callsigns of PSK Reporter",
            refused.len(),
            nonstd.len()
        );
    }

    /// The **ceiling** on what the plausibility verdict lets through: the counts of `phantom_survival_rates` (the same
    /// deterministic LCG, 2 M uniform 77-bit payloads) held per message type as a test, so that a loosening of the verdict
    /// has to move these numbers on purpose. A real signal the verdict refuses is a recall loss (it was `DM100ZM` and
    /// `LZ365BM` in `20m_busy` until the `c58` digit run), a CRC survivor it lets through is a phantom that SIC would subtract:
    /// this is the second half of that trade, in numbers. Update the constants **with the measurement that justifies the change**, in the same commit.
    ///
    /// Release only (about 0.5 s there, tens of seconds in a debug build).
    #[test]
    #[cfg_attr(debug_assertions, ignore = "2 M payloads: run in release")]
    fn phantom_survival_is_bounded() {
        const N: usize = 2_000_000;
        // measured 2026-11-26 (`phantom_survival_rates`): 652 496 and 11 153 before the c58 digit-run loosening (S1); 654 566 and
        // 13 223 after it (+0.32 %). The next stage (a four-character prefix, S1b) would be 661 079 and 19 736: it waits for tier C's noise slots.
        const UNPACKED: usize = 1_030_375;
        const KEPT_MAX: usize = 654_566;
        const I3_4_UNPACKED: usize = 250_135;
        const I3_4_KEPT_MAX: usize = 13_223;
        let mut x: u64 = 0x2026_0920_0000_0001;
        let mut next_bit = || {
            x = x
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            ((x >> 33) & 1) as u8
        };
        let (mut unpacked, mut kept) = (0usize, 0usize);
        let (mut u4, mut k4, mut u5, mut k5) = (0usize, 0usize, 0usize, 0usize);
        for _ in 0..N {
            let mut m = [0u8; 77];
            for b in m.iter_mut() {
                *b = next_bit();
            }
            let i3 = read_bits(&m, 74, 3) as u8;
            if unpack77(&m).is_none() {
                continue;
            }
            unpacked += 1;
            let ok = is_plausible_payload(&m);
            kept += ok as usize;
            match i3 {
                4 => {
                    u4 += 1;
                    k4 += ok as usize;
                }
                5 => {
                    u5 += 1;
                    k5 += ok as usize;
                }
                _ => {}
            }
        }
        // WSJT-X's own acceptance (`unpack77` success) is the ceiling's denominator and does not move
        assert_eq!(
            unpacked, UNPACKED,
            "unpack77's acceptance moved: the port, not the verdict"
        );
        assert_eq!(u4, I3_4_UNPACKED);
        assert!(
            kept <= KEPT_MAX,
            "the verdict lets {kept} uniform payloads through, ceiling {KEPT_MAX}"
        );
        assert!(
            k4 <= I3_4_KEPT_MAX,
            "i3=4 survivors {k4}, ceiling {I3_4_KEPT_MAX}"
        );
        // EU VHF contest with both calls unresolved: refused outright (a 44 % rise in the phantom population otherwise)
        assert!(u5 > 0 && k5 == 0, "i3=5 survivors {k5} of {u5}");
    }

    /// rc1 `packjt77.f90:1632-1640` — telemetry, 71 bits as 18 hex digits (`format(3z6.6)`):
    /// the leading zeros stay. Expected texts from rc1's own `unpack77`.
    #[test]
    fn telemetry_decodes_as_eighteen_hex_digits() {
        let m = bits77(&[
            (0, 23, 0x12_3456),
            (23, 24, 0x78_9ABC),
            (47, 24, 0xDE_F012),
            (71, 3, 5),
        ]);
        assert_eq!(unpack77(&m).as_deref(), Some("123456789ABCDEF012"));
        let z = bits77(&[(23, 24, 0x00_00AB), (47, 24, 0xCD_0000), (71, 3, 5)]);
        assert_eq!(unpack77(&z).as_deref(), Some("0000000000ABCD0000"));
    }

    /// `packjt77.f90:387` — WSPR type 1, `CALL GRID4 DBM`.
    #[test]
    fn wspr_type1_decodes_call_grid_power() {
        let grid = pack_grid4("PM95").expect("PM95 packs");
        // idbm raw 6 -> round(6*10/3) = 20 dBm. itype 1 needs j49 = j50 = 0.
        let m = bits77(&[(0, 28, call28()), (28, 15, grid), (43, 5, 6), (71, 3, 6)]);
        assert_eq!(unpack77(&m).as_deref(), Some("JA1ABC PM95 20"));
        // `idbm` out of the 0..60 range is upstream's rejection, and the
        // reason a random 5-bit field fails instead of rendering.
        let bad = bits77(&[(0, 28, call28()), (28, 15, grid), (43, 5, 31), (71, 3, 6)]);
        assert!(
            unpack77(&bad).is_none(),
            "idbm 31 -> 103 dBm must be refused"
        );
    }

    /// `packjt77.f90:403` — WSPR type 2, base-36 prefix or suffix.
    #[test]
    fn wspr_type2_decodes_prefix_and_suffix() {
        // "ABC" = 10*36^2 + 11*36 + 12. itype 2 needs j50 = 1.
        let pfx = bits77(&[
            (0, 28, call28()),
            (28, 16, 13_368),
            (44, 5, 6),
            (49, 1, 1),
            (71, 3, 6),
        ]);
        assert_eq!(unpack77(&pfx).as_deref(), Some("ABC/JA1ABC 20"));
        // Suffix form: npfx - NZZZ = 10 -> 'A'.
        let sfx = bits77(&[
            (0, 28, call28()),
            (28, 16, 46_656 + 10),
            (44, 5, 6),
            (49, 1, 1),
            (71, 3, 6),
        ]);
        assert_eq!(unpack77(&sfx).as_deref(), Some("JA1ABC/A 20"));
    }

    /// `packjt77.f90:444` — WSPR type 3, hashed call plus a 6-char grid.
    #[test]
    fn wspr_type3_decodes_hashed_call_and_grid() {
        // PM95 in the 25-bit grid field, with the j5 = j6 = 24 sentinel
        // that upstream uses for a four-character grid.
        let igrid6 = 15 * 1_125_000 + 12 * 62_500 + 9 * 6_250 + 5 * 625 + 24 * 25 + 24;
        // itype 3 needs j50 = 0, j49 = 1, j48 = 0.
        let m = bits77(&[(0, 22, 1234), (22, 25, igrid6), (48, 1, 1), (71, 3, 6)]);
        assert_eq!(unpack77(&m).as_deref(), Some("<...> PM95"));
    }

    /// `packjt77.f90:616` — nothing can have introduced the hash a
    /// `CQ <...>` would need, so the shape is never a message.
    #[test]
    fn cq_rejects_a_hashed_second_call() {
        let hashed = NTOKENS + 7;
        let grid = pack_grid4("PM95").expect("PM95 packs");
        let m = bits77(&[(0, 28, 2), (29, 28, hashed), (59, 15, grid), (74, 3, 1)]);
        assert!(
            unpack77(&m).is_none(),
            "CQ <...> must be refused; got {:?}",
            unpack77(&m)
        );
    }
}

#[cfg(test)]
mod upstream_packer_fidelity_tests {
    use super::*;
    use crate::msg::q65::{pack77_q65_list_message, pack77_to_symbols};

    /// `packtext77` right-justifies (`w=adjustr(c13)`): the 13 info symbols of `K1ABC TNEW R `
    /// from a WSJT-X v3.3.0-beta1 `q65_set_list2` (`scripts/jttysim/q65_callers_oracle.f90`).
    /// Trailing blanks are padding, so with or without them it is the same message.
    #[test]
    fn free_text_is_right_justified_like_packtext77() {
        let want = [0, 26, 12, 52, 47, 1, 53, 44, 7, 55, 26, 48, 0];
        for text in ["K1ABC TNEW R", "K1ABC TNEW R "] {
            let bits = pack77_free_text(text).unwrap();
            assert_eq!(pack77_to_symbols(&bits), want, "{text:?}");
        }
        assert_eq!(
            unpack77(&pack77_free_text("JA/TK-001").unwrap()).unwrap(),
            "JA/TK-001"
        );
    }

    /// A one-letter prefix leaves room for a three-letter suffix at most. `W1ABCD` and `K1ABCD`
    /// used to lose their last letter and pack as `W1ABC` / `K1ABC`.
    #[test]
    fn a_sixth_character_is_not_dropped_from_a_one_letter_prefix_call() {
        assert_eq!(pack28("W1ABCD"), None);
        assert_eq!(pack28("K1ABCD"), None);
        assert!(pack28("W1ABC").is_some());
        assert!(
            pack28("KH6WAB").is_some(),
            "a two-letter prefix keeps all six"
        );
    }

    /// `CQ`, `DE` and `QRZ` are call-1 words; the second call is a callsign.
    #[test]
    fn cq_de_qrz_are_not_a_second_call() {
        assert!(pack77("CQ", "K1ABC", "FN42").is_some());
        for call2 in ["CQ", "DE", "QRZ"] {
            assert_eq!(pack77("K1ABC", call2, "FN42"), None, "{call2}");
        }
    }

    /// `genq65` for a list message that is not a standard one: free text cut to 13
    /// characters, or `None` (`*** bad message ***`) when those are not all free-text characters.
    #[test]
    fn a_list_message_that_is_not_standard_is_truncated_free_text() {
        let bits = pack77_q65_list_message("K1ABC", "TNEW", "FN42").unwrap();
        assert_eq!(unpack77(&bits).unwrap(), "K1ABC TNEW FN");
        assert!(pack77_q65_list_message("K1ABC", "<JA1AB", "FN42").is_none());
    }
}
