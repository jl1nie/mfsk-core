// SPDX-License-Identifier: GPL-3.0-only
//! Bit-exact row snapshots (tier A, `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md` S0): a flow's decodes written as one line each,
//! the 77 bits and every float as its bit pattern, so that a change that moves one decode, one Hz or one ulp of an SNR fails.
//!
//! A snapshot judges "the same build decodes the same before and after a change"; it is not a fidelity reference (that is
//! tier B against `jt9`). It is written once with `MFSK_SNAPSHOT_WRITE=1` and committed; a missing file fails. A committed snapshot is
//! read on other machines than the one that wrote it, so its float columns are compared within [`Tol::PLATFORM`] (the limits `decode_snapshot.rs`
//! has had since #579), the text and the 77 bits exactly; `MFSK_SNAPSHOT_STRICT=1` is bit for bit. [`compare`] (two flows, one machine) is exact.
//!
//! Shared by `mfsk-core/tests` and `hosttest/embedded-host/tests` (there through `#[path]`), so both write the same format.

use mfsk_core::engine::frame::DecodeResult;
use mfsk_core::msg::wsjt77::unpack77;

/// One decode: `flow  slot  bits(77, hex)  freq  dt  snr  hard_errors  pass  text`; floats as `f32::to_bits` in hex.
pub fn row(flow: &str, slot: &str, r: &DecodeResult) -> String {
    let bits = r.message77();
    let mut hex = String::with_capacity(20);
    for chunk in bits.chunks(4) {
        let nib = chunk.iter().fold(0u8, |a, &b| (a << 1) | (b & 1)) << (4 - chunk.len());
        hex.push(char::from_digit(nib as u32, 16).unwrap());
    }
    format!(
        "{flow}\t{slot}\t{hex}\t{:08x}\t{:08x}\t{:08x}\t{}\t{}\t{}",
        r.freq_hz.to_bits(),
        r.dt_sec.to_bits(),
        r.snr_db.to_bits(),
        r.hard_errors,
        r.pass,
        unpack77(bits).unwrap_or_default(),
    )
}

/// Compare `rows` with the committed snapshot at `path`, or write it when `MFSK_SNAPSHOT_WRITE` is set. On a difference, the
/// panic lists the first lines that differ (flow and slot first, so the culprit is named).
pub fn check(path: &str, rows: &[String]) {
    let got = rows.join("\n") + "\n";
    if std::env::var_os("MFSK_SNAPSHOT_WRITE").is_some() {
        std::fs::write(path, &got).expect("write the snapshot");
        eprintln!("snapshot written: {path} ({} rows)", rows.len());
        return;
    }
    let want = std::fs::read_to_string(path).unwrap_or_else(|e| {
        panic!("{path}: {e} (a missing snapshot is a failure; MFSK_SNAPSHOT_WRITE=1 writes it)")
    });
    if rows_match(&want, &got) {
        return;
    }
    compare(path, &want, &got);
}

/// How far a row of a committed snapshot may sit from its record on a machine other than the one that wrote it: **the limits of
/// `decode_snapshot.rs`'s `Tol::PLATFORM`** (#579, `docs/notes/snapshot_platform/`: each is 2.5-5 times the largest gap measured on an Apple
/// M5, a Zen 2 and a Zen 4 on glibc 2.44, where `log10f` and `atan2f` return other bits and the FFT kernel is another one). The text, the 77
/// bits and `pass` stay exact. CI's runner showed it again on 2026-11-30 (`the_faithful_rows_are_the_hosts`, 408 rows; the embedded rows,
/// 1 293): the same rows, the last 1-32 ulp of the SNR apart. `MFSK_SNAPSHOT_STRICT=1` makes every limit zero (bit for bit), as there.
/// The comparison of two flows on one machine ([`compare`]) stays bit for bit.
pub struct Tol {
    pub freq_hz: f32,
    pub dt_sec: f32,
    pub snr_db: f32,
    pub hard_errors: u32,
}

impl Tol {
    pub const PLATFORM: Tol = Tol {
        freq_hz: 5e-3,
        dt_sec: 1e-5,
        snr_db: 0.1,
        hard_errors: 2,
    };
    pub const EXACT: Tol = Tol {
        freq_hz: 0.0,
        dt_sec: 0.0,
        snr_db: 0.0,
        hard_errors: 0,
    };
}

fn tol() -> &'static Tol {
    if std::env::var_os("MFSK_SNAPSHOT_STRICT").is_some() {
        &Tol::EXACT
    } else {
        &Tol::PLATFORM
    }
}

/// Whether `got` is `want` line for line, the float columns (frequency, DT, SNR; and the hard-error count where the row has one: [`layout`])
/// within [`tol`], every other column (flow, slot, the 77 bits, `pass`, the text) equal.
pub fn rows_match(want: &str, got: &str) -> bool {
    rows_match_with(want, got, tol())
}

/// [`rows_match`] with the limits given.
pub fn rows_match_with(want: &str, got: &str, t: &Tol) -> bool {
    if want == got {
        return true;
    }
    let (w, g): (Vec<&str>, Vec<&str>) = (want.lines().collect(), got.lines().collect());
    w.len() == g.len() && w.iter().zip(&g).all(|(a, b)| row_match(a, b, t))
}

/// Where the float columns are, by the number of columns of a row: [`row`]'s nine (flow, slot, 77 bits, freq, dt, snr, hard errors, pass,
/// text) and the faithful FT8 test's six (flow, slot, freq, dt, snr, text). `(freq, dt, snr, hard errors)`.
fn layout(columns: usize) -> Option<(usize, usize, usize, Option<usize>)> {
    match columns {
        9 => Some((3, 4, 5, Some(6))),
        6 => Some((2, 3, 4, None)),
        _ => None,
    }
}

fn row_match(a: &str, b: &str, t: &Tol) -> bool {
    if a == b {
        return true;
    }
    let (fa, fb): (Vec<&str>, Vec<&str>) = (a.split('\t').collect(), b.split('\t').collect());
    let Some((cf, cd, cs, ch)) = layout(fa.len()).filter(|_| fa.len() == fb.len()) else {
        return false;
    };
    let bits = |s: &str| u32::from_str_radix(s, 16).ok().map(f32::from_bits);
    let near = |x: &str, y: &str, tol: f32| matches!((bits(x), bits(y)), (Some(x), Some(y)) if (x - y).abs() <= tol);
    fa.iter().zip(&fb).enumerate().all(|(i, (x, y))| {
        x == y
            || (i == cf && near(x, y, t.freq_hz))
            || (i == cd && near(x, y, t.dt_sec))
            || (i == cs && near(x, y, t.snr_db))
            || (Some(i) == ch && matches!((x.parse::<u32>(), y.parse::<u32>()), (Ok(x), Ok(y)) if x.abs_diff(y) <= t.hard_errors))
    })
}

/// Panic unless `got` is `want` line for line, the float columns within [`tol`] ([`rows_match`]: the same limits as [`check`], so a runner whose rounding is a
/// last bit away from the machine that wrote the rows does not fail; `MFSK_SNAPSHOT_STRICT` makes it exact); `what` names the reference in the message.
pub fn compare(what: &str, want: &str, got: &str) {
    if rows_match(want, got) {
        return;
    }
    let w: Vec<&str> = want.lines().collect();
    let g: Vec<&str> = got.lines().collect();
    let only_want: Vec<&&str> = w.iter().filter(|l| !g.contains(l)).take(8).collect();
    let only_got: Vec<&&str> = g.iter().filter(|l| !w.contains(l)).take(8).collect();
    panic!(
        "{what}: {} rows recorded, {} now; first recorded rows that are gone: {only_want:#?}; first new rows: {only_got:#?}",
        w.len(),
        g.len()
    );
}
