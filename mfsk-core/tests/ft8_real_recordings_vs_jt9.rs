// SPDX-License-Identifier: GPL-3.0-only
//! Tier B: ft8_lib's 22 real FT8 recordings against what WSJT-X's own `jt9` decodes from them.
//!
//! The recordings are ft8_lib's `test/wav` (kgoba/ft8_lib 9fec6ca3, MIT), the 22 that ft8_lib ships a
//! `.txt` for, vendored in `embedded-poc/assets/` (`191111_*.wav`, `websdr_test{1..13}.wav`). The
//! reference is every line `jt9 -8 -d 3 -L 200 -H 3000` of WSJT-X v3.3.0-beta6 printed for each
//! (`scripts/build_jt9_upstream.sh ../WSJT-X v3.3.0-beta6`; the task `ft8/t1` of
//! `scripts/upstream_tasks.json`), in `tests/fixtures/ft8_lib_jt9_beta6.tsv`: 402 decodes. v3.2.0-rc1
//! prints 401, the same less `EA8PP JA6VQA -16` in `websdr_test5`, a decode this crate already made.
//! Not ft8_lib's own `.txt` lists, on which `jt9` itself gets 71 %.
//!
//! Until 0.16 seven of the 22 were vendored and the rest compared by hand with `bench/ft8-compare`
//! (`docs/notes/FT8_REAL_VS_JT9.md`): a comparison that has to be remembered at a release is one that
//! gets skipped, so all 22 are here (#726).
//!
//! The decoder is the request `ft8_sweep`'s `t1` task makes: `DecodeParams::for_band((200, 3000))`,
//! `Depth::Deep`, `ApMode::Full` (AP on, no callsigns, so the CQ hypothesis only). Every `jt9` decode
//! must be found (recall 402 of 402). A decode `jt9` lacks must be one of the six listed in
//! [`ATTESTED`], each with the evidence that it is a real signal; any other is a phantom and fails.
//!
//! Cases the tables have carried, for when one moves:
//! - `191111_110130`: `DO2JHE LZ1JZ -13` is `jt9`'s by OSD at 29 hard errors on LLRs that differ from ours
//!   in one to four signs (the last group of each half of the multi-symbol bit metrics, #721). The margin
//!   is thin by nature: a platform whose FFT rounds differently (rustfft's NEON kernel on aarch64) could
//!   flip it. CI tier B runs on x86-64 only; if this fails elsewhere, compare `jt9`'s LLRs first.
//! - `191111_110645`: `CQ UB3AQS KO85` (-12 dB) sits 9 Hz from one of seven copies of a +22 dB signal that
//!   `jt9` decodes and subtracts three times; the crate's DT dedupe dropped two until #721.
//! - `websdr_test11`: `<...> DA0FONTANE`, `i3=4`'s 11-character call (#721). `K3ZK IK2ZDT RR73` sits 10 Hz
//!   from one of six copies of a splattering signal, each subtracted as `ft8b.f90` does (#721).
//! - `websdr_test5`: `CQ DO6AZ JO50` is the blind-CQ AP pass at nsync 9 (#721).
//! - `websdr_test2`: `CQ IZ8IQO JM89` (-25 dB, AP) needs `sync8.f90`'s lag grid (#721).
//!
//! SNR is held to `jt9`'s within 4 dB on every row. On the 402: mean +0.04 dB, SD 0.35, 90 % within
//! -0.4..+0.5 dB; the largest are `websdr_test7`'s `LZ2KV PE0TS 73` (+3.4) and `CU2DX SP6DXH -19` (+2.2).
//! Until #747 the FT8 baseline was fitted over 0-6000 Hz instead of the decode band, which left 8 rows
//! 4-6.4 dB off, clustered by recording (SD 1.29).
//!
//! **In every build with `fft-rustfft`, `fixed-point` included** (T1 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md`): the faithful
//! pipeline is the host's whatever embedded flows are compiled beside it. **In `full,cells-flow` (the faithful pipeline beside the cells flows, `old-s3-flow` off) this whole file passes, 24 of 24; pre-push and CI run it so (S5).** Under `full,fixed-point` (which includes `old-s3-flow`) it fails 12 of 24 tests (21 before S3 gave the xsnr2 SNR and gate back to `Decoder<Ft8>`: 2026-11-30); what is left is the half-step
//! search and class C (`FIXED_POINT_CFG_INVENTORY.md`), re-keyed in S5. No whole-file gate runs it under `fixed-point` until then; `scripts/pre-push-check.sh` runs the 12 that pass, by
//! name, so that S3 stays pinned.
//!
//! [`the_faithful_rows_are_the_hosts`] holds the pipeline's rows bit for bit to the f32 build's, on x86-64 Linux (the target the
//! snapshot was written on: another libm or FFT kernel rounds differently, which is "equivalent", not "the same").
#![cfg(feature = "fft-rustfft")]

#[allow(dead_code)]
mod common;
#[path = "common/snapshot.rs"]
#[allow(dead_code)]
mod snapshot;
use common::golden::{DecodeView, GoldenEntry, GoldenSet, Tolerances, assert_golden};
use common::load_wav_i16;

use mfsk_core::decoder::{ApMode, DecodeParams, Decoder, Depth, SlotInput};
use mfsk_core::ft8::Ft8;

const REFERENCE: &str = include_str!("fixtures/ft8_lib_jt9_beta6.tsv");

/// Decodes `jt9` lacks, with the evidence each is a real signal (`docs/notes/FT8_REAL_VS_JT9.md`,
/// "The outputs `jt9` lacks"; no ground truth exists for these recordings).
const ATTESTED: &[(&str, &str, &str)] = &[
    // No callsign seen elsewhere in the corpus; recovered in 6 of 16 noisy copies. Undecided.
    ("191111_110215", "SP7NHS YC2FCE -15", "undecided"),
    (
        "websdr_test1",
        "CQ EA5OL IM99",
        "attested elsewhere in the corpus",
    ),
    // Continues a QSO `jt9` decodes in the next recording (`GM0LIR UA9SIX -09`).
    ("websdr_test2", "UA9SIX GM0LIR R-07", "QSO sequence"),
    (
        "websdr_test4",
        "CQ CU2DX HM77",
        "attested elsewhere in the corpus",
    ),
    // CU2DX on 1011 Hz, DT 0.2 in other recordings; KO96 is an R2 grid.
    (
        "websdr_test7",
        "CU2DX R2DQA KO96",
        "callsign and frequency elsewhere",
    ),
    // `jt9`'s exact text in another recording, same 940 Hz and DT -0.6.
    ("websdr_test7", "EA8PP JH0INP PM96", "jt9's text elsewhere"),
];

fn reference(file: &str) -> Vec<GoldenEntry> {
    REFERENCE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .filter_map(|l| {
            let f: Vec<&str> = l.split('\t').collect();
            (f[0] == file).then(|| {
                let msg: &'static str = Box::leak(f[4].to_string().into_boxed_str());
                GoldenEntry::msg(msg)
                    .at(f[1].parse().unwrap(), f[2].parse().unwrap())
                    .snr(f[3].parse().unwrap())
            })
        })
        .collect()
}

fn decode(path: &str) -> Vec<DecodeView> {
    let audio = load_wav_i16(path);
    let params = DecodeParams::for_band((200.0, 3000.0))
        .depth(Depth::Deep)
        .ap(ApMode::Full);
    Decoder::<Ft8>::new(params)
        .decode(&SlotInput::i16(&audio))
        .rows
        .into_iter()
        .map(|r| DecodeView {
            msg: r.decoded.text.clone(),
            freq_hz: r.decoded.freq_hz,
            dt_sec: r.decoded.dt_sec,
            snr_db: Some(r.decoded.snr_db),
        })
        .collect()
}

/// Every `jt9` decode of `file`, and nothing else but its attested extras.
fn check(file: &'static str, path: &str) {
    let expected = reference(file);
    assert!(!expected.is_empty(), "{file}: not in the fixture");
    let attested: Vec<&str> = ATTESTED
        .iter()
        .filter(|(f, ..)| *f == file)
        .map(|(_, m, _)| *m)
        .collect();
    let views = decode(path);
    let extras: Vec<&str> = views
        .iter()
        .filter(|d| !expected.iter().any(|g| g.msg == d.msg))
        .map(|d| d.msg.as_str())
        .collect();
    for e in &extras {
        assert!(
            attested.contains(e),
            "{file}: `{e}` is not in jt9's list and not an attested decode: a phantom until shown otherwise"
        );
    }
    let expected: &'static [GoldenEntry] = Box::leak(expected.into_boxed_slice());
    assert_golden(
        &views,
        &GoldenSet {
            name: file,
            expected,
            min_hits: expected.len(),
            max_extra: attested.len(),
        },
        Tolerances::default(),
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
                    concat!(env!("CARGO_MANIFEST_DIR"), "/../embedded-poc/assets/", $file, ".wav"),
                );
            }
        )*
    };
}

recordings! {
    recording_191111_110115_matches_jt9 => "191111_110115",
    recording_191111_110130_matches_jt9 => "191111_110130",
    recording_191111_110145_matches_jt9 => "191111_110145",
    recording_191111_110200_matches_jt9 => "191111_110200",
    recording_191111_110215_matches_jt9 => "191111_110215",
    recording_191111_110615_matches_jt9 => "191111_110615",
    recording_191111_110630_matches_jt9 => "191111_110630",
    recording_191111_110645_matches_jt9 => "191111_110645",
    recording_191111_110700_matches_jt9 => "191111_110700",
    recording_websdr_test1_matches_jt9 => "websdr_test1",
    recording_websdr_test2_matches_jt9 => "websdr_test2",
    recording_websdr_test3_matches_jt9 => "websdr_test3",
    recording_websdr_test4_matches_jt9 => "websdr_test4",
    recording_websdr_test5_matches_jt9 => "websdr_test5",
    recording_websdr_test6_matches_jt9 => "websdr_test6",
    recording_websdr_test7_matches_jt9 => "websdr_test7",
    recording_websdr_test8_matches_jt9 => "websdr_test8",
    recording_websdr_test9_matches_jt9 => "websdr_test9",
    recording_websdr_test10_matches_jt9 => "websdr_test10",
    recording_websdr_test11_matches_jt9 => "websdr_test11",
    recording_websdr_test12_matches_jt9 => "websdr_test12",
    recording_websdr_test13_matches_jt9 => "websdr_test13",
}

/// The fixture is all 22 and nothing else: a recording dropped from it, or one added without a test,
/// fails here rather than passing silently.
#[test]
fn the_fixture_is_the_22_recordings() {
    let mut files: Vec<&str> = REFERENCE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .map(|l| l.split('\t').next().unwrap())
        .collect();
    files.dedup();
    assert_eq!(files.len(), 22, "{files:?}");
    assert_eq!(
        REFERENCE.lines().filter(|l| !l.starts_with('#')).count(),
        402
    );
}

/// The faithful pipeline's rows on the 22 recordings, bit for bit (text, and the bits of frequency, DT and SNR), against the
/// snapshot written from the `full,internal-testing` build (`MFSK_SNAPSHOT_WRITE=1` rewrites it). **Fails if** the pipeline in a
/// build with the embedded flows compiled in (`fixed-point`) is not the host's: it still is not (2026-11-30), until the end of the plan's S5.
#[cfg(all(target_arch = "x86_64", target_os = "linux"))]
#[test]
fn the_faithful_rows_are_the_hosts() {
    let mut files: Vec<&str> = REFERENCE
        .lines()
        .filter(|l| !l.starts_with('#') && !l.is_empty())
        .map(|l| l.split('\t').next().unwrap())
        .collect();
    files.dedup();
    let mut rows = Vec::new();
    for file in files {
        let path = format!(
            "{}/../embedded-poc/assets/{file}.wav",
            env!("CARGO_MANIFEST_DIR")
        );
        for d in decode(&path) {
            rows.push(format!(
                "faithful_deep_ap\t{file}\t{:08x}\t{:08x}\t{:08x}\t{}",
                d.freq_hz.to_bits(),
                d.dt_sec.to_bits(),
                d.snr_db.unwrap_or(f32::NAN).to_bits(),
                d.msg
            ));
        }
    }
    snapshot::check(
        concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/fixtures/ft8_faithful_rows.tsv"
        ),
        &rows,
    );
}
