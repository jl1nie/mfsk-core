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

/// The faithful FT8 test's own rows have six columns (no 77 bits, hard errors or `pass`): the CI run's rows, as the log printed them.
#[test]
fn the_six_column_rows_of_the_faithful_test_take_the_same_limits() {
    let rec = "faithful_deep_ap\t191111_110615\t4406a000\t3f6ccccc\tc1287976\tRK6AH JH1AJT -05\n\
               faithful_deep_ap\twebsdr_test11\t44354000\t3e9eb852\tc115a616\tZ81D W3GQ EM95\n\
               faithful_deep_ap\twebsdr_test12\t45038200\t3e051eb8\t40a24f58\tIZ2ODN LZ3CQ +03\n";
    let run = "faithful_deep_ap\t191111_110615\t4406a000\t3f6ccccc\tc1287974\tRK6AH JH1AJT -05\n\
               faithful_deep_ap\twebsdr_test11\t44354000\t3e9eb852\tc115a618\tZ81D W3GQ EM95\n\
               faithful_deep_ap\twebsdr_test12\t45038200\t3e051eb8\t40a24f68\tIZ2ODN LZ3CQ +03\n";
    assert!(rows_match_with(rec, run, P));
    assert!(!rows_match_with(rec, run, X));
    // a different text, a different frequency (0x447a0000 = 1000 Hz against 0x447a0ccd, 0.1 Hz), a row lost
    assert!(!rows_match_with(
        rec,
        &run.replace("Z81D W3GQ", "Z81D W3GX"),
        P
    ));
    assert!(!rows_match_with(
        rec,
        &run.replace("44354000\t3e9eb852", "44354ccd\t3e9eb852"),
        P
    ));
    assert!(!rows_match_with(rec, run.lines().next().unwrap(), P));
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
