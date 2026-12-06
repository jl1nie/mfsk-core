//! FT4 cells flow (`mfsk_core::ft4::cells`, an option for the MCU profiles P0 and P1; `docs/notes/FT4_CELLS_DESIGN.md`): tier A (the store's geometry, the
//! producer streamed against the whole slot, the search on synthesised stations, the preset) and tier B (the WSJT-X recording
//! against `jt9`, a synthesised busy slot, the noise-only precision guard, SNR accuracy).
//!
//! Needs `fixed-point` (the cells' FFT is the sc16 one): run by `scripts/pre-push-check.sh`'s fixed-point line.
#![cfg(all(feature = "ft4", feature = "ft8", feature = "cells-flow"))]

#[allow(dead_code)]
mod common;

use common::channel::AwgnChannel;
use mfsk_core::Mode;
use mfsk_core::encoder::{TxAudio, encode};
use mfsk_core::ft4::cells::{
    BIN_HZ, Ft4Cells, Ft4CellsOptions, Ft4CellsProducer, Ft4CellsWorker, HOP, NSPS, decode_slot,
    ft4_gain_shift_for_peak, search,
};
use mfsk_core::msg::wsjt77::unpack77;

/// The length of the synthesised slots: the generated FT4 corpora's (6.05 s).
const SLOT: usize = 72_576;

fn to_i16(f: &[f32]) -> Vec<i16> {
    f.iter()
        .map(|&x| x.round().clamp(-32768.0, 32767.0) as i16)
        .collect()
}

/// A slot of `stations` `(message, carrier Hz, start offset in samples from DT = 0, amplitude)` in AWGN of `sigma`.
fn mixture(stations: &[(&str, f32, usize, f32)], sigma: f32, seed: u64) -> Vec<i16> {
    let mut f = vec![0.0f32; SLOT];
    for &(text, f0, off, amp) in stations {
        let tx = encode(Mode::Ft4, text).unwrap();
        let start = tx.tx_buffer_start(12_000) + off;
        for (i, x) in tx
            .synthesize(&TxAudio::new(12_000, f0).amplitude(amp))
            .iter()
            .enumerate()
        {
            if start + i < SLOT {
                f[start + i] += x;
            }
        }
    }
    AwgnChannel::new(sigma, seed).apply(&mut f);
    to_i16(&f)
}

/// `sigma` for a station of amplitude `amp` at `snr_db` in 2 500 Hz (power `amp^2 / 2`, noise `sigma^2 / 6000` a Hz).
fn sigma_for(amp: f32, snr_db: f32) -> f32 {
    (amp * amp / 2.0 * 6000.0 / 2500.0 / 10f32.powf(snr_db / 10.0)).sqrt()
}

fn whole_slot_store(audio: &[i16]) -> Ft4Cells {
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
    let mut p = Ft4CellsProducer::new(audio.len(), ft4_gain_shift_for_peak(peak));
    p.finish(audio);
    p.store().clone()
}

/// The top 30 candidates of a slot through `w`: what decodes, unpacked (`None` for what does not unpack).
fn decode_with(audio: &[i16], w: &mut Ft4CellsWorker) -> Vec<Option<String>> {
    let peak = audio.iter().map(|&v| (v as i32).abs()).max().unwrap_or(1);
    let mut p = Ft4CellsProducer::new(audio.len(), ft4_gain_shift_for_peak(peak));
    p.finish(audio);
    search(p.store(), 30)
        .iter()
        .filter_map(|c| w.decode_candidate(audio, c, None))
        .map(|r| unpack77(r.message77()))
        .collect()
}

fn texts(audio: &[i16], opts: &Ft4CellsOptions) -> Vec<String> {
    decode_slot(audio, opts)
        .iter()
        .map(|r| unpack77(r.message77()).unwrap_or_default())
        .collect()
}

/// A tone at bin `k`'s frequency, keyed from sample `s`: its rows' maximum is bin `k`, and the first row whose frame holds only
/// the tone is `ceil(s / HOP)`; the rows wholly before it read nothing of it. Fails if the bin width, the hop or the store's first
/// bin is wrong (each moves the maximum or the row).
#[test]
fn ft4_cells_geometry() {
    for (k, s) in [(20usize, 2_880usize), (144, 10_080), (280, 5_760)] {
        let f = k as f32 * BIN_HZ;
        let audio: Vec<i16> = (0..SLOT)
            .map(|n| {
                if n < s {
                    0
                } else {
                    (3000.0 * (core::f32::consts::TAU * f * n as f32 / 12_000.0).cos()) as i16
                }
            })
            .collect();
        let cells = whole_slot_store(&audio);
        let r_on = s.div_ceil(HOP) + 1;
        let row = cells.row(r_on).unwrap();
        let argmax = row.iter().enumerate().max_by_key(|(_, v)| **v).unwrap().0 + cells.first_bin();
        assert_eq!(
            argmax, k,
            "tone at bin {k}: the row's maximum is bin {argmax}"
        );
        // the last row whose frame ends before the tone starts reads only zeros
        let r_off = (s - NSPS) / HOP;
        assert!(
            cells.row(r_off).unwrap().iter().all(|&v| v == 0),
            "row {r_off} ends at sample {} before the tone at {s}, yet holds something",
            r_off * HOP + NSPS
        );
    }
}

/// Rows made from 256-sample blocks equal the whole-slot rows byte for byte, and a restarted producer makes the same bytes for
/// the next slot. Fails if a row reads a sample the caller has not given yet (`advance` would then differ from `finish`) or a row
/// of the last slot survives the restart.
#[test]
fn ft4_cells_producer_streams_as_whole_slot() {
    let audio = mixture(
        &[
            ("CQ JL1NIE PM95", 1500.0, 0, 1000.0),
            ("CQ K1ABC FN42", 700.0, 3000, 800.0),
        ],
        900.0,
        3,
    );
    let shift = ft4_gain_shift_for_peak(audio.iter().map(|&v| (v as i32).abs()).max().unwrap());
    let mut whole = Ft4CellsProducer::new(SLOT, shift);
    whole.finish(&audio);
    let mut stream = Ft4CellsProducer::new(SLOT, shift);
    for slot in 0..2 {
        if slot == 1 {
            stream.restart(shift);
        }
        let mut have = 0;
        while have < SLOT {
            have = (have + 256).min(SLOT);
            let filled = stream.advance(&audio, have);
            // every filled row's frame lies in the samples given
            if filled > 0 {
                assert!(
                    (filled - 1) * HOP + NSPS <= have,
                    "row {} before its samples",
                    filled - 1
                );
            }
        }
        stream.finish(&audio);
        for r in 0..whole.rows() {
            assert_eq!(
                stream.store().row(r),
                whole.store().row(r),
                "slot {slot}: row {r} differs between the streamed and the whole-slot producer"
            );
        }
    }
}

/// On a synthesised slot of five stations the top 30 of the search hold each station's carrier within one bin and its start
/// within one row; and a candidate is `ready` only once the store has every row its score reads. Fails if the search scores the
/// wrong tones or rows, or `ready` says yes too early.
#[test]
fn ft4_cells_search_finds_synthesised_stations() {
    let st = [
        ("CQ JL1NIE PM95", 1500.0f32, 0usize),
        ("CQ K1ABC FN42", 650.0, 1700),
        ("K1ABC JL1NIE R-10", 2210.0, 900),
        ("CQ DX W1AW FN31", 1020.0, 4100),
        ("JA1ZZZ W1AW 73", 2700.0, 300),
    ];
    let stations: Vec<(&str, f32, usize, f32)> =
        st.iter().map(|&(m, f, o)| (m, f, o, 1000.0)).collect();
    let audio = mixture(&stations, sigma_for(1000.0, -8.0), 5);
    let cells = whole_slot_store(&audio);
    let cands = search(&cells, 30);
    let dt0 = encode(Mode::Ft4, "CQ JL1NIE PM95")
        .unwrap()
        .tx_buffer_start(12_000)
        + NSPS;
    for &(m, f, off) in &st {
        let (b, r) = ((f / BIN_HZ).round() as i64, ((dt0 + off) / HOP) as i64);
        assert!(
            cands
                .iter()
                .any(|c| (c.carrier_bin as i64 - b).abs() <= 1 && (c.row0 - r).abs() <= 1),
            "{m} at bin {b} row {r} not among the top 30: {:?}",
            &cands[..5]
        );
    }
    for c in &cands {
        let need = c.rows_needed().max(0) as usize;
        assert!(c.ready(need) && (need == 0 || !c.ready(need - 1)));
    }
}

/// The preset is what was measured (`FT4_CELLS_DESIGN.md` sections 7, 8): a change to it has to change this test, and the golden
/// tests below run through it.
#[test]
fn ft4_cells_p0_preset() {
    let p = Ft4CellsOptions::p0();
    assert_eq!((p.max_cand, p.nsync_gate), (30, 10));
}

/// White Gaussian noise, no signal, 1 000 slots: nothing decodes through the preset, nor through it with the blind CQ and
/// `JL1NIE ??? ???` hypotheses (before the unpack check, seed 201 decoded a CRC-good word that unpacks to nothing). And the guard can fail: with the faithful
/// path's gate (`nsync > 8`) the same slots decode phantoms (3-4 in 1 000 on the probe, section 7). Fails if the preset's gate is
/// weakened or the search starts feeding the ladder noise the gate does not stop.
#[test]
fn ft4_cells_noise_only_precision_guard() {
    let p0 = Ft4CellsOptions::p0();
    let mut weak = p0;
    weak.nsync_gate = 8;
    weak.unpack_check = false;
    use rayon::prelude::*;
    let per_slot: Vec<(Vec<String>, usize)> = (0..1000u64)
        .into_par_iter()
        .map(|seed| {
            let mut f = vec![0.0f32; SLOT];
            AwgnChannel::new(1000.0, seed).apply(&mut f);
            let audio = to_i16(&f);
            let p: Vec<String> = texts(&audio, &p0)
                .into_iter()
                .map(|t| format!("slot {seed}: {t}"))
                .collect();
            let mut w = Ft4CellsWorker::new(&p0);
            w.set_ap(Some(&mfsk_core::msg::ApHint::new().with_call1("JL1NIE")));
            let ap: Vec<String> = decode_with(&audio, &mut w)
                .into_iter()
                .map(|t| format!("slot {seed} (AP): {t:?}"))
                .collect();
            (
                p.into_iter().chain(ap).collect(),
                texts(&audio, &weak).len(),
            )
        })
        .collect();
    let phantoms: Vec<String> = per_slot.iter().flat_map(|r| r.0.clone()).collect();
    let weak_phantoms: usize = per_slot.iter().map(|r| r.1).sum();
    eprintln!(
        "noise only, 1000 slots: preset {} phantoms (with AP too), gate 8 without the unpack check: {weak_phantoms}",
        phantoms.len()
    );
    assert!(
        phantoms.is_empty(),
        "phantoms through the preset: {phantoms:?}"
    );
    assert!(
        weak_phantoms > 0,
        "the guard cannot fail: gate 8 without the unpack check decodes nothing on these slots either"
    );
}

/// Measurement helper (not a gate): what the flow decodes on the WSJT-X recording and on synthesised slots, and the SNR it reports.
#[test]
#[ignore = "measurement: run with --ignored --nocapture"]
fn ft4_cells_measure() {
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    let raw = common::load_wav_i16_opt(&path).unwrap();
    let mut audio = vec![0i16; 90_000];
    let n = raw.len().min(90_000);
    audio[..n].copy_from_slice(&raw[..n]);
    for r in decode_slot(&audio, &Ft4CellsOptions::p0()) {
        eprintln!(
            "golden: {:>6.1} Hz {:+.2} s {:+.1} dB {}",
            r.freq_hz,
            r.dt_sec,
            r.snr_db,
            unpack77(r.message77()).unwrap_or_default()
        );
    }
    for snr in [-15.0f32, -12.0, -6.0, 0.0, 6.0, 40.0] {
        let mut got = Vec::new();
        for seed in 0..10 {
            let a = mixture(
                &[("CQ JL1NIE PM95", 1500.0, 0, 1000.0)],
                sigma_for(1000.0, snr),
                100 + seed,
            );
            for r in decode_slot(&a, &Ft4CellsOptions::p0()) {
                got.push((r.snr_db, r.dt_sec, r.freq_hz));
            }
        }
        eprintln!(
            "single station at {snr} dB: {} of 10 decoded, reported {:?}",
            got.len(),
            got.iter()
                .map(|g| (g.0 * 10.0).round() / 10.0)
                .collect::<Vec<_>>()
        );
    }
}

/// The WSJT-X FT4 sample against `jt9`'s 14 decodes (300-2 700 Hz): recall, nothing `jt9` does not report within its band, the
/// SNR within 2 dB of `jt9`'s (read off `getcandidates4.f90`'s score, as the faithful path does). The floor, **9 of 14**, is the
/// flow's, one pass and no subtraction: it misses `AC6BW KR9A R 559 WI` (-15 dB), `CQ RU W0FRC DM79` (-15), `W7BOB KJ7G RR73`
/// (-17), `NZ7P WA7JAY 589 CA` (-13) and `W9JA PY2APK RRR` (-9 dB, 42 Hz from `CQ RU AB5XS EM12` at -7: the strong-neighbour
/// case of the design note's section 7). The faithful path reaches 14 with three rounds of subtraction. Above 2 700 Hz (the file
/// holds five signals there, outside `jt9 -H 2700`) the three it decodes are allowed by name; any other decode there counts.
#[test]
fn ft4_cells_wsjtx_recording_against_jt9() {
    use common::ft4_golden::FT4_FULL_REFERENCE;
    use common::golden::{DecodeView, GoldenSet, Tolerances, assert_golden};
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .expect("the vendored golden/ft4 recording");
    let raw = common::load_wav_i16_opt(&path).expect("12 kHz mono PCM-16");
    let mut audio = vec![0i16; 90_000];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    // above 2 700 Hz only these three may decode: signals of the file outside `jt9 -H 2700` (upstream `lib/ft4/messages.txt`,
    // the 000045 slot of `File 2`); anything else there is a phantom and fails below
    const ABOVE_BAND: [&str; 3] = ["K4SQC VE3RX RR73", "CQ RU W1QA FN32", "CQ RU WS4WW FM17"];
    let out: Vec<_> = decode_slot(&audio, &Ft4CellsOptions::p0())
        .into_iter()
        .filter(|r| {
            !(r.freq_hz > 2700.0
                && ABOVE_BAND.contains(&unpack77(r.message77()).unwrap_or_default().as_str()))
        })
        .collect();
    assert_golden(
        &out,
        &GoldenSet {
            name: "FT4 000000_000002.wav, cells flow (p0)",
            expected: FT4_FULL_REFERENCE,
            min_hits: 9,
            max_extra: 0,
        },
        Tolerances {
            freq_hz: 12.0,
            dt_sec: 0.3,
            snr_db: 2.0,
        },
        |d| DecodeView {
            msg: unpack77(d.message77()).unwrap_or_default(),
            freq_hz: d.freq_hz,
            dt_sec: d.dt_sec,
            snr_db: Some(d.snr_db),
        },
    );
}

/// Ten synthesised busy slots, fifteen stations each (300-2 700 Hz at least 80 Hz apart, -16 to 0 dB, DT -0.1 .. +0.25 s),
/// deterministic: the stations missed are a recorded set ([`BUSY_MISSED`]), and no decode may be a message the slot does not
/// hold. Fails if the search, the refinement, the direct DFT or the gate loses or gains a station, or the flow invents one.
#[test]
fn ft4_cells_busy_synthesised_slots() {
    use rayon::prelude::*;
    const CALLS: [&str; 15] = [
        "K1ABC", "W9XYZ", "N2DEF", "KA1GHI", "WB4JKL", "AA5MNO", "KD6PQR", "W7STU", "N8VWX",
        "K0YZA", "VE3BCD", "JA1EFG", "DL2HIJ", "G4KLM", "F5NOP",
    ];
    // per slot: stations, decoded, missed messages, (seed, extra message)
    type SlotTally = (usize, usize, Vec<String>, Vec<(u64, String)>);
    let res: Vec<SlotTally> = (0..10u64)
        .into_par_iter()
        .map(|slot| {
            let mut lcg = slot
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let mut next = || {
                lcg = lcg
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                ((lcg >> 33) as f64 / (1u64 << 31) as f64) as f32
            };
            let mut freqs: Vec<f32> = Vec::new();
            while freqs.len() < 15 {
                let f = 300.0 + 2400.0 * next();
                if freqs.iter().all(|&g| (g - f).abs() >= 80.0) {
                    freqs.push(f);
                }
            }
            let sigma = 1000.0;
            let msgs: Vec<String> = (0..15)
                .map(|i| {
                    format!(
                        "CQ {} {}",
                        CALLS[(i + slot as usize) % 15],
                        ["FN42", "EM12", "PM95"][i % 3]
                    )
                })
                .collect();
            let st: Vec<(&str, f32, usize, f32)> = msgs
                .iter()
                .zip(&freqs)
                .map(|(m, &f)| {
                    let snr = -16.0 + 16.0 * next();
                    // the amplitude for this SNR against `sigma`: `sigma_for` inverted
                    let amp =
                        (sigma * sigma * 2.0 * 2500.0 / 6000.0 * 10f32.powf(snr / 10.0)).sqrt();
                    (m.as_str(), f, 600 + (next() * 4200.0) as usize, amp)
                })
                .collect();
            let audio = mixture(&st, sigma, 1000 + slot);
            let got = texts(&audio, &Ft4CellsOptions::p0());
            let hit = got.iter().filter(|t| msgs.contains(t)).count();
            let missed: Vec<(u64, String)> = msgs
                .iter()
                .filter(|m| !got.contains(m))
                .map(|m| (slot, m.clone()))
                .collect();
            let extra: Vec<String> = got.iter().filter(|t| !msgs.contains(t)).cloned().collect();
            (hit, msgs.len(), extra, missed)
        })
        .collect();
    let hits: usize = res.iter().map(|r| r.0).sum();
    let total: usize = res.iter().map(|r| r.1).sum();
    let extra: Vec<String> = res.iter().flat_map(|r| r.2.clone()).collect();
    let mut missed: Vec<(u64, String)> = res.iter().flat_map(|r| r.3.clone()).collect();
    missed.sort();
    eprintln!(
        "busy synthesised slots: {hits} of {total} decoded, {} not in the slots",
        extra.len()
    );
    assert!(extra.is_empty(), "decodes the slots do not hold: {extra:?}");
    // the set, not a count: a station lost while another is gained elsewhere would leave a count unchanged
    let want: Vec<(u64, String)> = BUSY_MISSED
        .iter()
        .map(|&(s, m)| (s, m.to_string()))
        .collect();
    assert_eq!(
        missed, want,
        "the stations missed changed ({hits} of {total} decoded)"
    );
}

/// The stations [`ft4_cells_busy_synthesised_slots`] does not decode, `(slot, message)`: 3 of 150 (2026-11-30, the preset `p0`'s gate `nsync > 10`;
/// 6 of 150 at `nsync > 11`, 2026-11-29, the refinement from the sync symbols' phases; 15 with the 3 x 3 grid it replaced). The three
/// gained at the lower gate are `(0, CQ AA5MNO PM95)`, `(2, CQ K0YZA EM12)` and `(5, CQ WB4JKL PM95)`; none lost, none extra. A decode
/// gained is a change to record here, as a decode lost is.
const BUSY_MISSED: [(u64, &str); 3] = [
    (1, "CQ AA5MNO EM12"),
    (5, "CQ W7STU PM95"),
    (7, "CQ KA1GHI PM95"),
];

/// A single station at -12 dB in ten noise draws: decoded every time, its SNR within 1.5 dB of the truth (the faithful path's
/// SNR formula on `getcandidates4.f90`'s score). Fails if the profile is read at the wrong frequency or from the wrong slot.
#[test]
fn ft4_cells_snr_of_a_synthesised_station() {
    for seed in 0..10u64 {
        let audio = mixture(
            &[("CQ JL1NIE PM95", 1500.0, 0, 1000.0)],
            sigma_for(1000.0, -12.0),
            200 + seed,
        );
        let out = decode_slot(&audio, &Ft4CellsOptions::p0());
        assert_eq!(out.len(), 1, "seed {seed}: {} decodes", out.len());
        assert!(
            (out[0].snr_db + 12.0).abs() <= 1.5,
            "seed {seed}: SNR {:.1} for a -12 dB station",
            out[0].snr_db
        );
    }
}

/// The board bench's input (`m5stack-cores3-app/src/bin/ft4_cells_bench.rs`): the top 30 candidates of `ft4_golden_audio.bin` as a
/// Rust table, and what the host decodes from each (the bench checks it decodes the same).
#[test]
#[ignore = "generator: run with --ignored --nocapture and paste the table into the bench"]
fn ft4_cells_bench_candidates() {
    let raw = std::fs::read(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../embedded-poc/assets/ft4_golden_audio.bin"
    ))
    .unwrap();
    let audio: Vec<i16> = raw
        .as_chunks::<2>()
        .0
        .iter()
        .map(|b| i16::from_le_bytes(*b))
        .collect();
    let cells = whole_slot_store(&audio);
    let opts = Ft4CellsOptions::p0();
    let mut w = mfsk_core::ft4::cells::Ft4CellsWorker::new(&opts);
    println!("const CANDS: [(usize, i64, i32); 30] = [");
    for c in search(&cells, 30) {
        let m = w
            .decode_candidate(&audio, &c, None)
            .map(|r| unpack77(r.message77()).unwrap_or_default());
        println!(
            "    ({}, {}, {}), // {}",
            c.carrier_bin,
            c.row0,
            c.score,
            m.unwrap_or_else(|| "-".into())
        );
    }
    println!("];");
}

/// The search keeps only a top `12 n` of the positions (8.6 kB for 30, not 0.5 MB): its candidates are exactly those of the search over
/// every position, on synthesised busy slots, noise-only slots and the WSJT-X sample, for several `n`. Fails if the kept set, its order
/// (score, then scan order) or the fallback when the selection runs out differs from the full sort.
#[test]
fn ft4_cells_search_top_n_equals_the_full_search() {
    use mfsk_core::ft4::cells::search_all_positions;
    let mut slots: Vec<Vec<i16>> = (0..5u64)
        .map(|seed| {
            mixture(
                &[
                    ("CQ JL1NIE PM95", 1500.0, 0, 1000.0),
                    ("CQ K1ABC FN42", 640.0, 1800, 700.0),
                    ("CQ W1AW FN31", 2400.0, 600, 400.0),
                ],
                sigma_for(1000.0, -6.0),
                300 + seed,
            )
        })
        .collect();
    for seed in 0..5u64 {
        let mut f = vec![0.0f32; SLOT];
        AwgnChannel::new(1000.0, 400 + seed).apply(&mut f);
        slots.push(to_i16(&f));
    }
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .unwrap();
    slots.push(common::load_wav_i16_opt(&path).unwrap());
    for (i, audio) in slots.iter().enumerate() {
        let cells = whole_slot_store(audio);
        for n in [1usize, 5, 12, 30, 100] {
            assert_eq!(
                search(&cells, n),
                search_all_positions(&cells, n),
                "slot {i}, n {n}"
            );
        }
    }
}

#[path = "common/snapshot.rs"]
mod snapshot;

/// T3 of `docs/notes/FIXED_POINT_DECOUPLING_PLAN.md` for FT4: `Ft4CellsOptions::p0()`'s decodes, bit for bit, on the vendored
/// recording and six synthesised busy slots, recorded **before** the plan's first change. The plan's steps (the FT8 staircase's BP
/// kind, step and xsnr2 made values; the feature split, which moves `demux_pair` and the 16-bit planner) must leave every row as it
/// is. **Fails if** the FT4 cells flow decodes anything differently; seen to fail once (2026-11-30) with `nsync_gate` 11 -> 10.
/// `MFSK_SNAPSHOT_WRITE=1` rewrites `tests/fixtures/ft4_cells_rows.tsv`.
#[test]
fn ft4_cells_decode_as_recorded() {
    const CALLS: [&str; 8] = [
        "K1ABC", "W9XYZ", "N2DEF", "KA1GHI", "WB4JKL", "AA5MNO", "KD6PQR", "W7STU",
    ];
    const GRIDS: [&str; 8] = [
        "FN42", "EN61", "FN20", "FN31", "EM73", "EM12", "DM79", "CN87",
    ];
    let opts = Ft4CellsOptions::p0();
    let mut rows = Vec::new();
    let path = common::corpus::golden_path_or_upstream(
        "ft4/000000_000002.wav",
        Some("FT4/000000_000002.wav"),
    )
    .expect("the vendored golden/ft4 recording");
    let raw = common::load_wav_i16_opt(&path).expect("12 kHz mono PCM-16");
    let mut audio = vec![0i16; 90_000];
    let n = raw.len().min(audio.len());
    audio[..n].copy_from_slice(&raw[..n]);
    rows.extend(
        decode_slot(&audio, &opts)
            .iter()
            .map(|r| snapshot::row("ft4_cells_p0", "000000_000002", r)),
    );
    for seed in 0..6u64 {
        let texts: Vec<String> = (0..8)
            .map(|i| format!("CQ {} {}", CALLS[(i + seed as usize) % 8], GRIDS[i]))
            .collect();
        let stations: Vec<(&str, f32, usize, f32)> = texts
            .iter()
            .enumerate()
            .map(|(i, t)| {
                let f = 400.0 + 290.0 * i as f32 + 13.0 * seed as f32;
                let off = ((seed as usize) * 331 + i * 97) % 2400;
                (t.as_str(), f, off, 1000.0)
            })
            .collect();
        let slot = mixture(&stations, sigma_for(1000.0, -15.0 + seed as f32), seed);
        rows.extend(
            decode_slot(&slot, &opts)
                .iter()
                .map(|r| snapshot::row("ft4_cells_p0", &format!("synth{seed}"), r)),
        );
    }
    snapshot::check(
        concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/tests/fixtures/ft4_cells_rows.tsv"
        ),
        &rows,
    );
}
