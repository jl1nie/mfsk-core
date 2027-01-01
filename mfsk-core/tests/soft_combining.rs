//! Independent noise on repeated transmissions. In each fixture all single
//! periods fail, including the one on which combining succeeds.
#![cfg(all(
    feature = "fft-rustfft",
    feature = "ft8",
    not(feature = "fixed-point-llr")
))]

use mfsk_core::Mode;
use mfsk_core::decoder::{
    AnyDecoder, DecodeMethod, Depth, ParamField, SlotInput, Stage, default_params, params_read,
};
use mfsk_core::encoder::{TxAudio, encode};
use std::sync::Mutex;

const CQ: &str = "CQ JA1ABC PM95";

fn audio(mode: Mode, text: &str, freq: f32, db: f32, seed: u32) -> Vec<i16> {
    let frame = encode(mode, text)
        .unwrap()
        .synthesize(&TxAudio::new(12_000, freq));
    let m = mode.meta();
    let start = m.tx_buffer_start_samples_12k as usize;
    let mut x = seed.wrapping_mul(2_654_435_761).wrapping_add(1);
    // Uniform noise, RMS 5000. Nominal signal power relative to a 2500 Hz band.
    let amp = 5000.0 * (2.0 * 2500.0 / 6000.0 * 10.0f32.powf(db / 10.0)).sqrt();
    (0..m.slot_samples_12k as usize)
        .map(|i| {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let noise = (x >> 16) as i16 as f32 * (5000.0 * 3f32.sqrt() / 32768.);
            let s = i
                .checked_sub(start)
                .and_then(|k| frame.get(k))
                .copied()
                .unwrap_or_default();
            (s * amp + noise) as i16
        })
        .collect()
}

fn repeated(mode: Mode, freq: f32, db: f32, seeds: &[u32], beacon: bool) {
    let text = if beacon { "K1ABC FN42 37" } else { CQ };
    let params = default_params(mode).depth(Depth::Fast);
    assert!(!params.averaging);
    assert!(params_read(mode).contains(ParamField::Averaging));
    let mut single = AnyDecoder::new(mode, params.clone());
    let mut combined = AnyDecoder::new(mode, params.averaging(true));
    for (i, &seed) in seeds.iter().enumerate() {
        let x = audio(mode, text, freq, db, seed);
        let period = 100 + i as i64 * if beacon { 1 } else { 2 };
        let slot = SlotInput::i16(&x).period(period);
        assert!(single.decode(&slot).rows.is_empty(), "{mode:?} seed {seed}");
        let streamed = Mutex::new(Vec::new());
        let result = combined.decode_with(&slot, &|r| {
            streamed
                .lock()
                .unwrap()
                .push((r.decoded.text.clone(), r.detail.method));
        });
        if i + 1 < seeds.len() {
            assert!(result.rows.is_empty(), "{mode:?} seed {seed}");
        } else {
            assert_eq!(result.rows.len(), 1, "{mode:?}");
            let row = &result.rows[0];
            let method = Some(DecodeMethod::SoftCombined {
                periods: seeds.len() as u8,
            });
            assert_eq!(row.decoded.text, text);
            assert_eq!(row.detail.method, method);
            assert!(
                streamed
                    .into_inner()
                    .unwrap()
                    .contains(&(text.to_string(), method))
            );
        }
    }
}

#[test]
fn repeated_weak_messages_across_binary_modes() {
    repeated(Mode::Ft8, 1500., -20., &[7, 8], false);
    #[cfg(feature = "ft4")]
    repeated(Mode::Ft4, 1500., -17., &[1, 2, 3], false);
    #[cfg(feature = "fst4")]
    repeated(Mode::Fst4S15, 1000., -21., &[5, 7, 8], false);
    #[cfg(feature = "fst4w")]
    repeated(Mode::Fst4W120, 1500., -33., &[6, 7, 8], true);
    #[cfg(feature = "jt9")]
    repeated(Mode::Jt9, 1500., -26., &[6, 7], false);
    #[cfg(feature = "wspr")]
    repeated(Mode::Wspr, 1500., -31., &[1, 2], true);
}

fn ft8() -> AnyDecoder {
    AnyDecoder::new(
        Mode::Ft8,
        default_params(Mode::Ft8).depth(Depth::Fast).averaging(true),
    )
}

#[test]
fn period_identity_direction_and_expiry() {
    let a = audio(Mode::Ft8, CQ, 1500., -20., 7);
    let b = audio(Mode::Ft8, CQ, 1500., -20., 8);
    for (first, next) in [
        (Some(10), Some(10)),
        (Some(10), Some(11)),
        (Some(10), Some(8)),
        (Some(10), Some(26)),
        (Some(10), None),
        (None, Some(12)),
    ] {
        let mut d = ft8();
        assert!(d.decode_i16(&a, first).rows.is_empty());
        assert!(d.decode_i16(&b, next).rows.is_empty());
    }
    let mut d = ft8();
    assert!(d.decode_i16(&a, Some(10)).rows.is_empty());
    d.clear();
    assert!(d.decode_i16(&b, Some(12)).rows.is_empty());

    let mut d = ft8();
    assert!(d.decode_i16(&a, Some(10)).rows.is_empty());
    d.params_mut().averaging = false;
    assert!(d.decode_i16(&a, Some(11)).rows.is_empty());
    d.params_mut().averaging = true;
    assert!(d.decode_i16(&b, Some(12)).rows.is_empty());
}

#[test]
fn lone_file_and_opposite_slot_leave_the_other_direction_intact() {
    let a = audio(Mode::Ft8, CQ, 1500., -20., 7);
    let b = audio(Mode::Ft8, CQ, 1500., -20., 8);
    let reply = audio(Mode::Ft8, "JA1ABC K1ABC -12", 1500., -5., 3);
    let mut d = ft8();
    assert!(d.decode_i16(&a, Some(10)).rows.is_empty());
    assert!(d.decode_i16(&b, None).rows.is_empty());
    let row = &d.decode_i16(&reply, Some(11)).rows[0];
    assert_eq!(row.decoded.text, "JA1ABC K1ABC -12");
    assert!(!matches!(
        row.detail.method,
        Some(DecodeMethod::SoftCombined { .. })
    ));
    let result = d.decode_i16(&b, Some(12));
    assert_eq!(
        result.rows[0].detail.method,
        Some(DecodeMethod::SoftCombined { periods: 2 })
    );
    // Successful recovery retires the evidence used to obtain it.
    assert!(d.decode_i16(&a, Some(14)).rows.is_empty());
}

#[test]
fn changed_payload_and_noise_do_not_replay_old_text() {
    let mut d = ft8();
    for i in 0..12 {
        let x = match i {
            0 => audio(Mode::Ft8, CQ, 1500., -20., 7),
            1 => audio(Mode::Ft8, "CQ JA1ABC PM96", 1500., -21., 8),
            _ => audio(Mode::Ft8, CQ, 1500., f32::NEG_INFINITY, i),
        };
        let result = d.decode_i16(&x, Some(i64::from(i) * 2));
        assert!(
            result
                .rows
                .iter()
                .all(|r| !matches!(r.detail.method, Some(DecodeMethod::SoftCombined { .. })))
        );
    }
}

#[cfg(feature = "jt9")]
#[test]
fn jt9_changed_grid_cannot_recover_an_earlier_grid() {
    // These signals share the first 56 payload bits. A whole-word
    // agreement check accepted PM95 on the PM97 transmission.
    let mut d = AnyDecoder::new(
        Mode::Jt9,
        default_params(Mode::Jt9).depth(Depth::Fast).averaging(true),
    );
    for (i, grid) in ["PM95", "PM96", "PM97", "PM98"].iter().enumerate() {
        let text = format!("CQ JA1ABC {grid}");
        let x = audio(Mode::Jt9, &text, 1500., -26., 168 + i as u32);
        let result = d.decode_i16(&x, Some(200 + 2 * i as i64));
        assert!(result.rows.iter().all(|r| r.decoded.text == text));
    }
}

#[test]
fn staged_ft8_counts_only_completed_periods() {
    let mut d = AnyDecoder::new(Mode::Ft8, default_params(Mode::Ft8).averaging(true));
    for seed in 1..=4 {
        let x = audio(Mode::Ft8, CQ, 1500., -22., seed);
        let index = i64::from(seed) * 2;
        for &end in d.prefix_points() {
            let early = d.decode_prefix(&SlotInput::i16(&x[..end]).period(index));
            assert!(early.rows.is_empty());
        }
        let slot = SlotInput::i16(&x).period(index);
        let result = d.decode_prefix(&slot);
        if seed < 4 {
            assert!(result.rows.is_empty());
        } else {
            let row = &result.rows[0];
            assert_eq!(row.decoded.text, CQ);
            assert_eq!(
                row.detail.method,
                Some(DecodeMethod::SoftCombined { periods: 4 })
            );
            assert_eq!(row.detail.stage, Some(Stage::Final));
            assert_eq!(d.decode_prefix(&slot).rows[0].detail, row.detail);
        }
    }
}

/// Compare the chance of reading a transmission at least once in four
/// periods with exactly the same audio on both paths. The changing-grid
/// control keeps the callsign and carrier fixed.
#[test]
#[ignore = "FT8 four-period sensitivity measurement, run with --release --ignored --nocapture"]
fn ft8_repeat_sweep() {
    let grids = [
        "CQ JA1ABC PM95",
        "CQ JA1ABC PM96",
        "CQ JA1ABC PM97",
        "CQ JA1ABC PM98",
    ];
    for (depth, db, trials) in [(Depth::Fast, -21., 100), (Depth::Deep, -22., 50)] {
        for change in [false, true] {
            let mut heard = [0, 0];
            let mut combined = 0;
            for trial in 0..trials {
                let params = default_params(Mode::Ft8).depth(depth);
                let mut decoders = [
                    AnyDecoder::new(Mode::Ft8, params.clone()),
                    AnyDecoder::new(Mode::Ft8, params.averaging(true)),
                ];
                let mut hit = [false; 2];
                for (i, grid) in grids.iter().enumerate() {
                    let text = if change { grid } else { CQ };
                    let x = audio(Mode::Ft8, text, 1500., db, 1000 + 4 * trial + i as u32);
                    for (d, found) in decoders.iter_mut().zip(&mut hit) {
                        for row in d.decode_i16(&x, Some(400 + i as i64 * 2)).rows {
                            *found |= row.decoded.text == text;
                            if matches!(row.detail.method, Some(DecodeMethod::SoftCombined { .. }))
                            {
                                assert_eq!(row.decoded.text, text, "trial {trial} slot {i}");
                                combined += 1;
                            }
                        }
                    }
                }
                for (n, found) in heard.iter_mut().zip(hit) {
                    *n += u32::from(found);
                }
            }
            eprintln!(
                "{depth:?} {db} dB changing grid {change}, {trials} trials, heard [off, on] = {heard:?}, {combined} combined rows"
            );
        }
    }
}
