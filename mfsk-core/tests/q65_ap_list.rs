//! Q65 AP-list (full-AP-list) integration tests.
//!
//! Validates the BP-free template-matching decoder
//! ([`mfsk_core::q65::Q65Candidate::ap_list`] +
//! [`mfsk_core::__internal::q65::DecodeRequest::ap_list`]) on synthetic
//! audio plus the WSJT-X 6 m EME reference recording.

#![cfg(feature = "q65")]

use std::f32::consts::TAU;
#[allow(dead_code)]
mod common;
use common::load_wav_f32_opt as read_wsjtx_wav;
use std::path::PathBuf;

use mfsk_core::__internal::q65::DecodeRequest;
use mfsk_core::engine::alignment::Alignment;
use mfsk_core::fec::qra::Q65Codec;
use mfsk_core::fec::qra15_65_64::QRA15_65_64_IRR_E23;
use mfsk_core::q65::search::{SearchParams, default_search_params};
use mfsk_core::q65::{
    Q65Candidate, Q65a30, Q65a60, decode_candidate, standard_qso_codewords, synthesize_standard,
    synthesize_standard_for,
};

const FS: f32 = 12_000.0;
const FS_U: u32 = 12_000;
const REF_BW: f32 = 2_500.0;
const SLOT_SAMPLES: usize = 12_000 * 30;

struct Lcg {
    s: u64,
    spare: Option<f32>,
}
impl Lcg {
    fn new(seed: u64) -> Self {
        Self {
            s: seed.wrapping_add(1),
            spare: None,
        }
    }
    fn next(&mut self) -> u64 {
        self.s = self
            .s
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        self.s
    }
    fn uniform(&mut self) -> f32 {
        ((self.next() >> 11) as f32 + 1.0) / ((1u64 << 53) as f32 + 1.0)
    }
    fn gauss(&mut self) -> f32 {
        if let Some(x) = self.spare.take() {
            return x;
        }
        let u = self.uniform();
        let v = self.uniform();
        let mag = (-2.0 * u.ln()).sqrt();
        self.spare = Some(mag * (TAU * v).sin());
        mag * (TAU * v).cos()
    }
}

#[test]
fn ap_list_decodes_clean_qso_message() {
    // The standard candidate set built for ("K1ABC", "JA1ABC",
    // "PM95") includes the bare exchange "K1ABC JA1ABC PM95". A
    // clean, aligned synthesis of that message must be picked out
    // by the list decoder without BP and without an AP hint.
    let freq = 1500.0;
    let audio = synthesize_standard("K1ABC", "JA1ABC", "PM95", FS_U, freq, 0.3).expect("synth");
    let candidates = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");
    assert!(!candidates.is_empty());

    let result = decode_candidate::<Q65a30>(
        &audio,
        FS_U,
        &Q65Candidate::new(Alignment::new(0, freq)).ap_list(&candidates),
    )
    .expect("AP-list decode of a clean signal must succeed");
    assert_eq!(result.message, "K1ABC JA1ABC PM95");
    assert_eq!(
        result.iterations, 0,
        "list path should not run BP iterations"
    );
}

#[test]
fn ap_list_decodes_snr_template_messages() {
    // Pick an SNR exchange that's deep in the SNR ladder — confirms
    // the ladder generator emits the right report formats.
    for report in ["-12", "+05", "R-25", "R+10"] {
        let freq = 1500.0;
        let audio = synthesize_standard("K1ABC", "JA1ABC", report, FS_U, freq, 0.3).expect("synth");
        let candidates = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");
        let result = decode_candidate::<Q65a30>(
            &audio,
            FS_U,
            &Q65Candidate::new(Alignment::new(0, freq)).ap_list(&candidates),
        )
        .unwrap_or_else(|| panic!("AP-list decode failed for report {report}"));
        assert_eq!(result.message, format!("K1ABC JA1ABC {report}"));
    }
}

#[test]
fn ap_list_returns_none_when_message_not_in_list() {
    // Synthesise a message whose template is NOT in the list — the
    // list decoder must reject it (returning None) rather than
    // misdecode to a near-neighbour candidate.
    let freq = 1500.0;
    // Build a list for K1ABC/JA1ABC, but transmit a different his_call.
    let audio = synthesize_standard("K1ABC", "JA9XYZ", "RR73", FS_U, freq, 0.3).expect("synth");
    let candidates = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");

    let result = decode_candidate::<Q65a30>(
        &audio,
        FS_U,
        &Q65Candidate::new(Alignment::new(0, freq)).ap_list(&candidates),
    );
    assert!(
        result.is_none(),
        "list decoder must reject messages outside its candidate set, \
         got {:?}",
        result.map(|d| d.message)
    );
}

#[test]
fn ap_list_with_suffix_dx_call_returns_none_when_message_not_in_list() {
    // The 411-entry list of a /R DX call: a message outside it is still rejected.
    let freq = 1500.0;
    let audio = synthesize_standard("JA1ABC", "K9XYZ/R", "RR73", FS_U, freq, 0.3).expect("synth");
    let candidates = standard_qso_codewords("JA1ABC", "K1ABC/R", "FN42");
    assert_eq!(candidates.len(), 411);
    let result = decode_candidate::<Q65a30>(
        &audio,
        FS_U,
        &Q65Candidate::new(Alignment::new(0, freq)).ap_list(&candidates),
    );
    assert!(
        result.is_none(),
        "list decoder must reject messages outside its candidate set, got {:?}",
        result.map(|d| d.message)
    );
}

#[test]
fn ap_list_with_suffix_dx_call_finds_its_message() {
    let freq = 1500.0;
    let audio = synthesize_standard("JA1ABC", "K1ABC/R", "-10", FS_U, freq, 0.3).expect("synth");
    let candidates = standard_qso_codewords("JA1ABC", "K1ABC/R", "FN42");
    let result = decode_candidate::<Q65a30>(
        &audio,
        FS_U,
        &Q65Candidate::new(Alignment::new(0, freq)).ap_list(&candidates),
    )
    .expect("decode");
    assert_eq!(result.message, "JA1ABC K1ABC/R -10");
}

#[test]
fn ap_list_with_suffix_dx_call_finds_a_hashed_candidate() {
    // `<JA1ABC> K1ABC/R RR73` (entry 210, Type 4) is in the 411 list only. Seeded noise, as
    // in the threshold test above.
    let freq = 1500.0;
    let snr_db = -20.0_f32;
    let amp = (4.0 * 10_f32.powf(snr_db / 10.0) * REF_BW / FS).sqrt();
    let mut bits = mfsk_core::msg::wsjt77::pack77_message(
        "<JA1ABC> K1ABC/R RR73",
        &mfsk_core::msg::wsjt77::Pack77Options::new(),
    )
    .expect("packs")
    .bits;
    mfsk_core::msg::q65::q65_rr73_fixup(&mut bits);
    let tones = mfsk_core::q65::encode_channel_symbols(&bits);
    let pcm = mfsk_core::engine::tx::synthesize::<Q65a30>(&tones, FS_U, freq, amp);
    let mut slot = vec![0.0_f32; SLOT_SAMPLES];
    let start = FS_U as usize;
    let n = pcm.len().min(slot.len() - start);
    slot[start..start + n].copy_from_slice(&pcm[..n]);
    let mut rng = Lcg::new(7);
    for s in slot.iter_mut() {
        *s += rng.gauss();
    }
    let candidates = standard_qso_codewords("JA1ABC", "K1ABC/R", "FN42");
    let params = SearchParams {
        freq_min_hz: 200.0,
        freq_max_hz: 3_000.0,
        time_tolerance_early_sec: 2.4,
        time_tolerance_late_sec: 2.4,
        score_threshold: 0.05,
        max_candidates: 16,
    };
    let r = DecodeRequest::<Q65a30>::new(&slot, FS_U, 0, params)
        .ap_list(&candidates)
        .decode();
    println!(
        "q65 <JA1ABC> K1ABC/R RR73 at {snr_db} dB: {:?}",
        r.iter().map(|d| d.message.clone()).collect::<Vec<_>>()
    );
    assert!(
        r.iter().any(|d| d.message == "<...> K1ABC/R RR73"),
        "not decoded: {:?}",
        r.iter().map(|d| d.message.clone()).collect::<Vec<_>>()
    );
}

#[test]
fn ap_list_with_suffix_dx_call_returns_none_on_silence() {
    let mut audio = vec![0.0_f32; SLOT_SAMPLES];
    let mut total = 0;
    for seed in [123u64, 124, 125] {
        let mut rng = Lcg::new(seed);
        for s in audio.iter_mut() {
            *s = 0.001 * rng.gauss();
        }
        for list in [
            standard_qso_codewords("K1ABC", "JA1ABC", "PM95"),
            standard_qso_codewords("JA1ABC", "K1ABC/R", "FN42"),
            // beta13's other shapes: a nonstandard MyCall with a suffixed DX call (the CQ and
            // RRR / RR73 / 73), the hashed forms for a nonstandard call either way, and the
            // 205-entry list a missing grid leaves.
            standard_qso_codewords("PJ4/K1ABC", "JA1ABC/P", "PM95"),
            standard_qso_codewords("PJ4/K1ABC", "JA1ABC", "PM95"),
            standard_qso_codewords("K1ABC", "PJ4/JA1ABC", "PM95"),
            standard_qso_codewords("K1ABC", "JA1ABC", ""),
        ] {
            let r = decode_candidate::<Q65a30>(
                &audio,
                FS_U,
                &Q65Candidate::new(Alignment::new(0, 1500.0)).ap_list(&list),
            );
            assert!(
                r.is_none(),
                "seed {seed}: false decode from noise, list {}",
                list.len()
            );
            total += r.is_some() as usize;
        }
    }
    println!("noise, 206 and 411 lists: {total} decodes in 3 slots each");
}

#[test]
fn ap_list_returns_none_on_silence() {
    // Sanity guard: no false positives on noise.
    let mut audio = vec![0.0_f32; SLOT_SAMPLES];
    let mut rng = Lcg::new(123);
    for s in audio.iter_mut() {
        *s = 0.001 * rng.gauss();
    }
    let candidates = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");
    let result = decode_candidate::<Q65a30>(
        &audio,
        FS_U,
        &Q65Candidate::new(Alignment::new(0, 1500.0)).ap_list(&candidates),
    );
    assert!(result.is_none(), "got false decode from silence");
}

#[test]
#[ignore = "slow: 6-seed comparison at threshold SNR; minutes in debug. CI runs via --include-ignored."]
fn ap_list_lifts_threshold_versus_plain_decode() {
    // Comparison sweep: AP-list is fundamentally a different
    // decoder from BP and trades convergence-on-arbitrary-messages
    // for stronger threshold on a known message set. At an SNR
    // where the plain BP path barely succeeds, the list path
    // should succeed at least as often, and ideally more often,
    // when the truth is in the list.
    let freq = 1500.0;
    let snr_db = -25.0; // a hair below the published Q65-30A threshold
    let snr_lin = 10_f32.powf(snr_db / 10.0);
    let amp = (4.0 * snr_lin * REF_BW / FS).sqrt();

    let candidates = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");
    let seeds = [11u64, 22, 33, 44, 55, 66];
    let mut plain_hits = 0usize;
    let mut list_hits = 0usize;

    for &seed in &seeds {
        let pcm = synthesize_standard("K1ABC", "JA1ABC", "PM95", FS_U, freq, amp).expect("synth");
        let mut slot = vec![0.0_f32; SLOT_SAMPLES];
        let start = FS_U as usize; // 1 s into the slot
        let n = pcm.len().min(slot.len() - start);
        slot[start..start + n].copy_from_slice(&pcm[..n]);
        let mut rng = Lcg::new(seed);
        for s in slot.iter_mut() {
            *s += rng.gauss();
        }

        let params = SearchParams {
            freq_min_hz: 200.0,
            freq_max_hz: 3_000.0,
            time_tolerance_early_sec: 2.4,
            time_tolerance_late_sec: 2.4,
            score_threshold: 0.05,
            max_candidates: 16,
        };
        let plain = !DecodeRequest::<Q65a30>::new(&slot, FS_U, 0, default_search_params())
            .decode()
            .is_empty();
        let listed = !DecodeRequest::<Q65a30>::new(&slot, FS_U, 0, params)
            .ap_list(&candidates)
            .decode()
            .is_empty();
        if plain {
            plain_hits += 1;
        }
        if listed {
            list_hits += 1;
        }
    }

    println!(
        "AP-list vs plain at {snr_db} dB: plain {}/{}, list {}/{}",
        plain_hits,
        seeds.len(),
        list_hits,
        seeds.len(),
    );

    assert!(
        list_hits >= plain_hits,
        "list path must not regress vs plain BP at threshold-ish SNR \
         (plain={plain_hits}, list={list_hits})"
    );
}

#[test]
fn ap_list_threshold_scales_with_list_size() {
    // The LLH threshold is adjusted by ln(N/3) so the false-decode
    // rate stays roughly constant as the list grows. This test
    // just pins the directional invariant: a longer list does NOT
    // reach further into noise (the BP path still does that). What
    // it should do is stay sharp on the right message.
    let freq = 1500.0;
    let audio = synthesize_standard("K1ABC", "JA1ABC", "73", FS_U, freq, 0.3).expect("synth");

    // Tiny list with the right answer — must succeed.
    let small_list = {
        let mut codec = Q65Codec::new(&QRA15_65_64_IRR_E23);
        let mut info = [0_i32; 13];
        let bits = mfsk_core::msg::wsjt77::pack77("K1ABC", "JA1ABC", "73").unwrap();
        info.copy_from_slice(&mfsk_core::msg::q65::pack77_to_symbols(&bits));
        let mut cw = [0_i32; 63];
        codec.encode(&info, &mut cw);
        vec![cw]
    };
    let small = decode_candidate::<Q65a30>(
        &audio,
        FS_U,
        &Q65Candidate::new(Alignment::new(0, freq)).ap_list(&small_list),
    );
    assert!(
        small.is_some(),
        "single-codeword list must accept the matching codeword"
    );

    // Full standard list (206) — also must succeed; the threshold
    // just needs to be loose enough to admit the true codeword.
    let full = standard_qso_codewords("K1ABC", "JA1ABC", "PM95");
    let result = decode_candidate::<Q65a30>(
        &audio,
        FS_U,
        &Q65Candidate::new(Alignment::new(0, freq)).ap_list(&full),
    )
    .unwrap();
    assert_eq!(result.message, "K1ABC JA1ABC 73");
}

// ─── WSJT-X 6 m EME reference (vendored golden) ──────────────────

fn samples_dir(rel: &str) -> Option<PathBuf> {
    // Every Q65 sub-mode directory WSJT-X ships is vendored under
    // `embedded-poc/assets/golden/q65/` (~23 MB beside the original
    // 60A/60D). Before that only 60A and 60D were, and the rest resolved
    // from `$WSJTX_SAMPLES_DIR` as optional — so six golden tests
    // (30A, 60B, 120D, 120E, 300A, and the 30A streaming parity) skipped
    // on CI and reported `ok`. `golden_subdir` panics under
    // `MFSK_REQUIRE_CORPUS`, which CI and the merge gate set.
    common::corpus::golden_subdir(&format!("q65/{rel}"))
}

#[test]
fn ap_list_decodes_eme_6m_w7gj_exchanges() {
    // 6 m EME reference: W7GJ is the well-known caller in this
    // recording. With a candidate list anchored on W7GJ as the
    // counterpart and a few likely correspondents, the list
    // decoder should pick out at least one of the actual on-air
    // exchanges (e.g. "W7GJ W1VD FN31") with no BP at all.
    let _ = synthesize_standard_for::<Q65a60>; // keep the symbol live for clarity
    let Some(dir) = samples_dir("60A_EME_6m") else {
        common::skip_or_fail("Q65 golden 6 m EME");
        return;
    };
    let entries: Vec<_> = std::fs::read_dir(&dir)
        .expect("read samples dir")
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("wav"))
        .collect();
    if entries.is_empty() {
        common::skip_or_fail("6 m EME sample dir empty");
        return;
    }

    // Build candidate sets covering several plausible W7GJ
    // counterparts seen in the reference recording.
    let counterparts: &[(&str, &str)] = &[("W1VD", "FN31"), ("VE1JF", "FN65"), ("N8JX", "EN73")];

    let nominal_mid = FS_U as usize * 30;
    let params = SearchParams {
        freq_min_hz: 200.0,
        freq_max_hz: 3_000.0,
        time_tolerance_early_sec: 30.0,
        time_tolerance_late_sec: 30.0,
        score_threshold: 0.05,
        max_candidates: 32,
    };

    let mut total_decodes = 0usize;
    for path in &entries {
        let audio = match read_wsjtx_wav(path) {
            Some(a) => a,
            None => continue,
        };
        let mut hit_any = false;
        for &(other, grid) in counterparts {
            let candidates = standard_qso_codewords("W7GJ", other, grid);
            let decodes = DecodeRequest::<Q65a60>::new(&audio, FS_U, nominal_mid, params)
                .ap_list(&candidates)
                .decode();
            for d in &decodes {
                println!(
                    "{} [list ({other}, {grid})]: {}",
                    path.file_name().unwrap().to_string_lossy(),
                    d.message
                );
            }
            if !decodes.is_empty() {
                hit_any = true;
                total_decodes += decodes.len();
            }
        }
        // Don't insist on every recording producing a hit — just
        // that the decoder runs without crashing.
        let _ = hit_any;
    }

    // Across the full set the AP-list path must produce at least
    // one decode — otherwise we've regressed the list scorer.
    assert!(
        total_decodes > 0,
        "AP-list decoder produced no decodes on the 6 m EME reference"
    );
    eprintln!("[info] 6 m EME total AP-list decodes: {total_decodes}");
}
