// SPDX-License-Identifier: GPL-3.0-only
//! Bit-exact row snapshots (tier A, `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md` S0): a flow's decodes written as one line each,
//! the 77 bits and every float as its bit pattern, so that a change that moves one decode, one Hz or one ulp of an SNR fails.
//!
//! A snapshot judges "the same build decodes the same before and after a change"; it is not a fidelity reference (that is
//! tier B against `jt9`). It is written once with `MFSK_SNAPSHOT_WRITE=1` and committed; a missing file fails.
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
    compare(path, &want, &got);
}

/// Panic unless `got` is `want` line for line; `what` names the reference in the message.
pub fn compare(what: &str, want: &str, got: &str) {
    if want == got {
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
