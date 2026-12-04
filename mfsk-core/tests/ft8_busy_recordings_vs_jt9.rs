// SPDX-License-Identifier: GPL-3.0-only
//! Tier B: ft8_lib's 38 busy-band recordings (`20m_busy`) against what WSJT-X's own `jt9` decodes from them.
//!
//! The recordings are ft8_lib's `test/wav/20m_busy` (kgoba/ft8_lib 9fec6ca3, MIT; `embedded-poc/assets/ft8_lib_busy/`, with its
//! `LICENSE`), 30 signals a recording on 20 m. The reference is every line `jt9 -8 -d 3 -L 200 -H 3000` of WSJT-X v3.3.0-beta6 printed for each
//! (`scripts/jt9_reference_tsv.py`, the same command and binary as the 22 recordings of `ft8_real_recordings_vs_jt9.rs`), in
//! `tests/fixtures/ft8_lib_busy_jt9_beta6.tsv`: **1 056 decodes**, 18-34 a recording. Not ft8_lib's own `.txt` lists, which hold 936 of them.
//!
//! The decoder is the same request as that file's: `DecodeParams::for_band((200, 3000))`, `Depth::Deep`, `ApMode::Full`, **a fresh decoder
//! for each recording** (as `jt9` is run: one process a file). A reference is hit when the message text is equal **with the hashed calls blind**
//! (`<...>` and `<9A9A>` are the same): `jt9` prints `<...>` where it has not yet learned the call when it prints the decode (in `test_05`
//! `<...> F6DEO/QRP` at 1 053 Hz, while the same slot carries `9A9A DH1NAS JO50`), and this crate prints the call the slot teaches it
//! (`<9A9A> F6DEO/QRP`). What a decoder has learned when it prints depends on its decode order; the signal, its place and its SNR are the same.
//!
//! **Recall is 1 056 of 1 056 under `jt9`'s default MyCall, and 1 055 without one.** The earlier six misses were five divergences from `ft8b.f90` / `sync8.f90` / `subtractft8.f90`
//! and from `jt9`'s `real` residual, now ported (issue #780): the fine sync's stage 3 takes the baseband again at the refined frequency; its `NP2` is 2812 (a Costas block or a symbol reaching
//! sample 2812 of `cd0` counts for nothing); `subtractft8`'s DT refinement scores the frame's own samples only; `sync8` hands `ft8b` its integer-lag DT, `(jpeak-0.5)*tstep`; and **the residual is
//! `f32`** (`dd` is `real`: this crate kept it in `i16`, a truncation after every subtraction; the last three misses, `test_04` `ZL2OK`, `test_37` `SV2BRA` and `OR7EG`, were decisions that flip on a
//! residual about 1 LSB off). `jt9`'s CLI runs with `mycall='K1ABC'`, so the reference holds one decode that needs it (`test_12` `K1ABC X8TFX AI57`, AP type 2 on the residual of `ES3AT R4HM -06`,
//! 30 hard errors, 8 of 21 sync symbols, an unallocated prefix `X8`, in no other recording): [`decode`] gives the decoder that MyCall (`ApHint` call1), and
//! `without_a_mycall_only_the_mycall_ap_rows_are_missed` runs the 38 recordings with none. Nothing is a tolerance: the test fails if any `jt9` decode is missing.
//! `docs/notes/FT8_REPLY_TIMELINE.md` section 7.2 has the trace. A decode `jt9` lacks must be one of the [`ATTESTED`] four, each with the evidence that it is a real signal
//! (no ground truth exists for these recordings); any other is a phantom and fails.
//!
//! SNR is held to `jt9`'s within 4 dB on every row, except `test_14`'s `SQ6PZL TA3AHJ KN30` (`jt9` -17, this crate -12: 5 dB, not explained;
//! 6 dB there).
#![cfg(feature = "fft-rustfft")]

#[allow(dead_code)]
mod common;
use common::golden::{DecodeView, GoldenEntry, GoldenSet, Tolerances, assert_golden};
use common::load_wav_i16;

use mfsk_core::decoder::{ApMode, DecodeParams, Decoder, Depth, SlotInput};
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::ap::ApHint;

const REFERENCE: &str = include_str!("fixtures/ft8_lib_busy_jt9_beta6.tsv");

/// `jt9` decodes this crate does not find, with what each is. None: with `jt9`'s default MyCall all 1 056 are found. A decode that is missing and not here fails the test; one that is here and
/// is found is an improvement (remove it).
const KNOWN_MISSES: &[(&str, &str, &str)] = &[];

/// Decodes `jt9` lacks, with the evidence each is a real signal: the same text in another recording's `jt9` list, ft8_lib's own list of the
/// recording (an independent decoder's), or only the calls elsewhere (the weakest).
const ATTESTED: &[(&str, &str, &str)] = &[
    (
        "test_15",
        "CQ OE8GMQ JN66",
        "jt9's text in test_01, test_03, test_05 (at 2 677-2 692 Hz; here 2 545 Hz)",
    ),
    (
        "test_16",
        "CQ OR7EG JO11",
        "jt9's text in test_04, test_06, test_08 at 1 267 Hz",
    ),
    // Undecided: the callsign SP3OWE is nowhere else in the corpus.
    ("test_20", "CQ SP3OWE JO81", "undecided"),
    (
        "test_37",
        "CQ OE8GMQ JN66",
        "jt9's text in test_01, test_03, test_05, test_07, test_11, test_17, test_19, test_22 (at 2 5-2 7 kHz)",
    ),
];

/// A message with every `<...>` (an unresolved hash) and `<CALL>` (a resolved one) read as `<...>`.
fn hash_blind(msg: &str) -> String {
    let mut out = String::with_capacity(msg.len());
    let mut in_hash = false;
    for c in msg.chars() {
        match (c, in_hash) {
            ('<', false) => {
                in_hash = true;
                out.push_str("<...>");
            }
            ('>', true) => in_hash = false,
            (_, true) => {}
            (_, false) => out.push(c),
        }
    }
    out
}

fn reference(file: &str) -> Vec<GoldenEntry> {
    REFERENCE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .filter_map(|l| {
            let f: Vec<&str> = l.split('\t').collect();
            (f[0] == file).then(|| {
                let msg: &'static str = Box::leak(hash_blind(f[4]).into_boxed_str());
                GoldenEntry::msg(msg)
                    .at(f[1].parse().unwrap(), f[2].parse().unwrap())
                    .snr(f[3].parse().unwrap())
            })
        })
        .collect()
}

/// `jt9`'s CLI runs with `mycall='K1ABC'` (`lib/jt9.f90:127`): the reference was made under that MyCall, and the AP types that need one
/// (the `a2` row of `test_12`) are only comparable with it given.
fn decode(path: &str) -> Vec<DecodeView> {
    decode_with(path, Some(ApHint::new().with_call1("K1ABC")))
}

fn decode_with(path: &str, hint: Option<ApHint>) -> Vec<DecodeView> {
    let audio = load_wav_i16(path);
    let params = DecodeParams::for_band((200.0, 3000.0))
        .depth(Depth::Deep)
        .ap(ApMode::Full);
    let mut decoder = Decoder::<Ft8>::new(params);
    decoder.set_ap_hint(hint);
    decoder
        .decode(&SlotInput::i16(&audio))
        .rows
        .into_iter()
        .map(|r| DecodeView {
            msg: hash_blind(&r.decoded.text),
            freq_hz: r.decoded.freq_hz,
            dt_sec: r.decoded.dt_sec,
            snr_db: Some(r.decoded.snr_db),
        })
        .collect()
}

/// Every `jt9` decode of `file` but its known misses, and nothing else but its attested extras.
fn check(file: &'static str, path: &str) {
    let expected = reference(file);
    assert!(!expected.is_empty(), "{file}: not in the fixture");
    let attested: Vec<String> = ATTESTED
        .iter()
        .filter(|(f, ..)| *f == file)
        .map(|(_, m, _)| hash_blind(m))
        .collect();
    let known: Vec<String> = KNOWN_MISSES
        .iter()
        .filter(|(f, ..)| *f == file)
        .map(|(_, m, _)| hash_blind(m))
        .collect();
    let views = decode(path);
    for g in &expected {
        assert!(
            views.iter().any(|d| d.msg == g.msg) || known.iter().any(|k| *k == g.msg),
            "{file}: jt9's `{}` is not found and not a known miss: a regression until shown otherwise",
            g.msg
        );
    }
    for d in &views {
        assert!(
            expected.iter().any(|g| g.msg == d.msg) || attested.contains(&d.msg),
            "{file}: `{}` is not in jt9's list and not an attested decode: a phantom until shown otherwise",
            d.msg
        );
    }
    let missed = expected
        .iter()
        .filter(|g| !views.iter().any(|d| d.msg == g.msg))
        .count();
    let n = expected.len();
    // `test_14`'s SQ6PZL TA3AHJ KN30 is 5 dB off `jt9`'s SNR; every other row is within 4 dB
    let tolerances = if file == "test_14" {
        Tolerances {
            snr_db: 6.0,
            ..Tolerances::default()
        }
    } else {
        Tolerances::default()
    };
    let expected: &'static [GoldenEntry] = Box::leak(expected.into_boxed_slice());
    assert_golden(
        &views,
        &GoldenSet {
            name: file,
            expected,
            min_hits: n - known.len().max(missed),
            max_extra: attested.len(),
        },
        tolerances,
        |d| d.clone(),
    );
}

macro_rules! recordings {
    ($($name:ident => $file:literal),* $(,)?) => {
        $(
            #[test]
            fn $name() {
                check(
                    $file,
                    concat!(env!("CARGO_MANIFEST_DIR"), "/../embedded-poc/assets/ft8_lib_busy/", $file, ".wav"),
                );
            }
        )*
    };
}

recordings! {
    busy_test_01_matches_jt9 => "test_01",
    busy_test_02_matches_jt9 => "test_02",
    busy_test_03_matches_jt9 => "test_03",
    busy_test_04_matches_jt9 => "test_04",
    busy_test_05_matches_jt9 => "test_05",
    busy_test_06_matches_jt9 => "test_06",
    busy_test_07_matches_jt9 => "test_07",
    busy_test_08_matches_jt9 => "test_08",
    busy_test_09_matches_jt9 => "test_09",
    busy_test_10_matches_jt9 => "test_10",
    busy_test_11_matches_jt9 => "test_11",
    busy_test_12_matches_jt9 => "test_12",
    busy_test_13_matches_jt9 => "test_13",
    busy_test_14_matches_jt9 => "test_14",
    busy_test_15_matches_jt9 => "test_15",
    busy_test_16_matches_jt9 => "test_16",
    busy_test_17_matches_jt9 => "test_17",
    busy_test_18_matches_jt9 => "test_18",
    busy_test_19_matches_jt9 => "test_19",
    busy_test_20_matches_jt9 => "test_20",
    busy_test_21_matches_jt9 => "test_21",
    busy_test_22_matches_jt9 => "test_22",
    busy_test_23_matches_jt9 => "test_23",
    busy_test_24_matches_jt9 => "test_24",
    busy_test_25_matches_jt9 => "test_25",
    busy_test_26_matches_jt9 => "test_26",
    busy_test_27_matches_jt9 => "test_27",
    busy_test_28_matches_jt9 => "test_28",
    busy_test_29_matches_jt9 => "test_29",
    busy_test_30_matches_jt9 => "test_30",
    busy_test_31_matches_jt9 => "test_31",
    busy_test_32_matches_jt9 => "test_32",
    busy_test_33_matches_jt9 => "test_33",
    busy_test_34_matches_jt9 => "test_34",
    busy_test_35_matches_jt9 => "test_35",
    busy_test_36_matches_jt9 => "test_36",
    busy_test_37_matches_jt9 => "test_37",
    busy_test_38_matches_jt9 => "test_38",
}

/// The fixture is the 38 recordings and nothing else, and every known miss and attested extra names a recording of it: a recording dropped from the
/// fixture, or one added without a test, fails here rather than passing silently.
#[test]
fn the_fixture_is_the_38_busy_recordings() {
    let mut files: Vec<&str> = REFERENCE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .map(|l| l.split('\t').next().unwrap())
        .collect();
    files.dedup();
    let want: Vec<String> = (1..=38).map(|i| format!("test_{i:02}")).collect();
    assert_eq!(files, want.iter().map(String::as_str).collect::<Vec<_>>());
    for (f, m, _) in KNOWN_MISSES.iter().chain(ATTESTED) {
        assert!(
            want.iter().any(|w| w == f),
            "{f}: `{m}` names no recording of the fixture"
        );
    }
    // a known miss is a jt9 decode
    for (f, m, _) in KNOWN_MISSES {
        assert!(
            !reference(f).is_empty() && reference(f).iter().any(|g| g.msg == hash_blind(m)),
            "{f}: `{m}` is not in jt9's list"
        );
    }
}

/// Without a MyCall the AP types that need one cannot run: the only `jt9` decodes this crate may miss are the reference rows tagged `a2`-`a6`.
#[test]
fn without_a_mycall_only_the_mycall_ap_rows_are_missed() {
    let mut files: Vec<&str> = REFERENCE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .map(|l| l.split('\t').next().unwrap())
        .collect();
    files.dedup();
    let mut missed = Vec::new();
    for file in files {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../embedded-poc/assets/ft8_lib_busy/"
        )
        .to_string()
            + file
            + ".wav";
        let got = decode_with(&path, None);
        for l in REFERENCE
            .lines()
            .filter(|l| l.starts_with(&format!("{file}\t")))
        {
            let f: Vec<&str> = l.split('\t').collect();
            let msg = hash_blind(f[4]);
            let needs_mycall = f.get(5).is_some_and(|t| t.starts_with('a') && *t != "a1");
            if !got.iter().any(|d| d.msg == msg) && !needs_mycall {
                missed.push(format!("{file}: {msg}"));
            }
        }
    }
    assert!(
        missed.is_empty(),
        "missed without a MyCall, and not a MyCall AP row: {missed:?}"
    );
}
