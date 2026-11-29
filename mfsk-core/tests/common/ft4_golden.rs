//! The WSJT-X FT4 sample's reference decodes (`golden/ft4/000000_000002.wav`, an `ft4sim_mult` rendering of 19 signals; the five
//! above 2 700 Hz are outside this list), shared by the tests that check a decoder against it.

use super::golden::GoldenEntry;

/// Every decode real `jt9 -5 -p 15 -L 300 -H 2700 -d 3` reports on
/// this recording — freq/dt/SNR captured from that exact run
/// (2026-08-14), not estimated. Previously message-only
/// (`GoldenEntry::msg`): `assert_golden` was checking recall and
/// precision on text alone, so a decode landing on the right
/// message at the *wrong* frequency or time would have passed
/// silently — the same blind spot this file's own SNR test
/// (below) already closed for SNR specifically.
pub static FT4_FULL_REFERENCE: &[GoldenEntry] = &[
    GoldenEntry {
        msg: "AC6BW KR9A R 559 WI",
        freq_hz: Some(2300.0),
        dt_sec: Some(0.2),
        snr_db: Some(-15.0),
    },
    GoldenEntry {
        msg: "CQ RU AB5XS EM12",
        freq_hz: Some(560.0),
        dt_sec: Some(-0.1),
        snr_db: Some(-7.0),
    },
    GoldenEntry {
        msg: "CQ RU N9OY EN43",
        freq_hz: Some(1640.0),
        dt_sec: Some(-0.2),
        snr_db: Some(-4.0),
    },
    GoldenEntry {
        msg: "CQ RU W0FRC DM79",
        freq_hz: Some(2560.0),
        dt_sec: Some(-0.3),
        snr_db: Some(-15.0),
    },
    GoldenEntry {
        msg: "K1JT WB4HXE 559 GA",
        freq_hz: Some(1910.0),
        dt_sec: Some(0.2),
        snr_db: Some(-11.0),
    },
    GoldenEntry {
        msg: "KB0VHA KA1YQC R 539 MA",
        freq_hz: Some(1149.0),
        dt_sec: Some(0.3),
        snr_db: Some(16.0),
    },
    GoldenEntry {
        msg: "N1TRK KB7RUQ RR73",
        freq_hz: Some(422.0),
        dt_sec: Some(-0.4),
        snr_db: Some(-10.0),
    },
    GoldenEntry {
        msg: "N1TRK N4FKH 569 VA",
        freq_hz: Some(297.0),
        dt_sec: Some(-0.2),
        snr_db: Some(-10.0),
    },
    GoldenEntry {
        msg: "NI6G W7DRW 569 AZ",
        freq_hz: Some(2567.0),
        dt_sec: Some(-0.3),
        snr_db: Some(-7.0),
    },
    GoldenEntry {
        msg: "NZ7P WA7JAY 589 CA",
        freq_hz: Some(727.0),
        dt_sec: Some(0.1),
        snr_db: Some(-13.0),
    },
    GoldenEntry {
        msg: "VE3LON K7RL R 549 WA",
        freq_hz: Some(2067.0),
        dt_sec: Some(0.3),
        snr_db: Some(5.0),
    },
    GoldenEntry {
        msg: "W7BOB KJ7G RR73",
        freq_hz: Some(2413.0),
        dt_sec: Some(-0.4),
        snr_db: Some(-17.0),
    },
    GoldenEntry {
        msg: "W9JA PY2APK RRR",
        freq_hz: Some(520.0),
        dt_sec: Some(-0.3),
        snr_db: Some(-9.0),
    },
    GoldenEntry {
        msg: "WD9IGY KX1X 73",
        freq_hz: Some(2310.0),
        dt_sec: Some(0.2),
        snr_db: Some(-1.0),
    },
];
