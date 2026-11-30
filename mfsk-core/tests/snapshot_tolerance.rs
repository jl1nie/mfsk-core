//! The committed row snapshots are read on other machines than the one that wrote them: the float columns tolerate what #579 measured across
//! machines (`Tol::PLATFORM`, the limits of `decode_snapshot.rs`), and nothing else (`common/snapshot.rs`).
#[path = "common/snapshot.rs"]
#[allow(dead_code)]
mod snapshot;
use snapshot::{Tol, rows_match_with};

const P: &Tol = &Tol::PLATFORM;
const X: &Tol = &Tol::EXACT;

/// Rows of the CI run `46381734574` (2026-11-30, `the_faithful_rows_are_the_hosts`): recorded here, and what the runner made of them.
#[test]
fn the_ci_runners_last_bits_of_an_snr_are_within_the_platform_limits() {
    // the rows have 9 columns: flow, slot, bits, freq, dt, snr, hard errors, pass, text (the SNR bits are the CI run's)
    let rec = "faithful_deep_ap\t191111_110615\t4406a000\t447a0000\t3f6ccccc\tc1287976\t3\t0\tRK6AH JH1AJT -05\n";
    let run = "faithful_deep_ap\t191111_110615\t4406a000\t447a0000\t3f6ccccc\tc1287974\t3\t0\tRK6AH JH1AJT -05\n";
    assert!(rows_match_with(rec, run, P));
    assert!(
        !rows_match_with(rec, run, X),
        "bit for bit (MFSK_SNAPSHOT_STRICT=1) still sees it"
    );
}

/// The limits are not a hole: a different message, different 77 bits, `pass`, a decode lost or gained, and a move past the platform limits fail.
#[test]
fn a_change_beyond_the_platform_limits_still_fails() {
    let row = |bits: &str, f: f32, dt: f32, snr: f32, hard: u32, pass: u32, text: &str| {
        format!(
            "f\tslot\t{bits}\t{:08x}\t{:08x}\t{:08x}\t{hard}\t{pass}\t{text}\n",
            f.to_bits(),
            dt.to_bits(),
            snr.to_bits()
        )
    };
    let base = row("4406a000", 1000.0, 0.3, -10.5, 3, 0, "RK6AH JH1AJT -05");
    assert!(rows_match_with(&base, &base, X));
    assert!(
        !rows_match_with(
            &base,
            &row("4406a000", 1000.0, 0.3, -10.5, 3, 0, "RK6AX JH1AJT -05"),
            P
        ),
        "text"
    );
    assert!(
        !rows_match_with(
            &base,
            &row("4406a001", 1000.0, 0.3, -10.5, 3, 0, "RK6AH JH1AJT -05"),
            P
        ),
        "77 bits"
    );
    assert!(
        !rows_match_with(
            &base,
            &row("4406a000", 1000.0, 0.3, -10.5, 3, 1, "RK6AH JH1AJT -05"),
            P
        ),
        "pass"
    );
    assert!(!rows_match_with(&base, "", P), "a decode lost");
    assert!(
        !rows_match_with(&base, &format!("{base}{base}"), P),
        "a decode gained"
    );
    // inside the limits
    assert!(
        rows_match_with(
            &base,
            &row("4406a000", 1000.004, 0.3, -10.55, 5, 0, "RK6AH JH1AJT -05"),
            P
        ),
        "inside: 4 mHz, 0.05 dB, 2 hard errors"
    );
    // past them
    assert!(
        !rows_match_with(
            &base,
            &row("4406a000", 1000.05, 0.3, -10.5, 3, 0, "RK6AH JH1AJT -05"),
            P
        ),
        "0.05 Hz"
    );
    assert!(
        !rows_match_with(
            &base,
            &row("4406a000", 1000.0, 0.3, -10.7, 3, 0, "RK6AH JH1AJT -05"),
            P
        ),
        "0.2 dB"
    );
    assert!(
        !rows_match_with(
            &base,
            &row("4406a000", 1000.0, 0.3, -10.5, 6, 0, "RK6AH JH1AJT -05"),
            P
        ),
        "3 more hard errors"
    );
    assert!(
        !rows_match_with(
            &base,
            &row("4406a000", 1000.0, 0.31, -10.5, 3, 0, "RK6AH JH1AJT -05"),
            P
        ),
        "DT 0.01 s"
    );
}
