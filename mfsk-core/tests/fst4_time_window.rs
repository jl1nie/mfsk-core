//! FST4's time search window is `fst4_sync_search`'s (`fst4_decode.f90:1175-1184`): starts
//! 0-3 s into the period (DT -1 to +2 s), or `emedelay + 1` +- 1.5 s when `emedelay` is set.
#![cfg(feature = "fst4")]

#[allow(dead_code)]
mod common;

use common::channel::AwgnChannel;
use mfsk_core::decoder::{Decoder, SlotInput};
use mfsk_core::fst4::Fst4s60;
use mfsk_core::{Mode, encoder};

/// The DT read for `CQ K1ABC FN42` sent `dt` seconds late, if it decodes.
fn read(dt: f32, eme_delay: bool) -> Option<f32> {
    let tx = encoder::encode(Mode::Fst4S60, "CQ K1ABC FN42").unwrap();
    let sig = tx.synthesize(&encoder::TxAudio::new(12_000, 1000.0));
    let start = ((1.0 + dt) * 12_000.0).round() as usize;
    let mut slot = vec![0.0f32; 60 * 12_000];
    for (s, v) in slot[start..].iter_mut().zip(&sig) {
        *s = *v;
    }
    AwgnChannel::new(3.0, 7).apply(&mut slot);
    let pcm: Vec<i16> = slot
        .iter()
        .map(|v| (v * 1000.0).clamp(-32000.0, 32000.0) as i16)
        .collect();
    let mut dec = Decoder::<Fst4s60>::with_defaults();
    dec.params_mut().eme_delay = eme_delay;
    dec.decode(&SlotInput::i16(&pcm).period(0))
        .rows
        .iter()
        .find(|r| r.decoded.text.trim() == "CQ K1ABC FN42")
        .map(|r| r.decoded.dt_sec)
}

#[test]
fn searches_the_starts_upstream_searches() {
    for dt in [-1.0, 0.0, 1.8, 2.0] {
        let got = read(dt, false).unwrap_or_else(|| panic!("DT {dt} not decoded"));
        assert!((got - dt).abs() < 0.2, "DT {dt} read {got}");
    }
    assert_eq!(read(2.4, false), None, "past the window");
}

#[test]
fn eme_delay_centres_the_search_on_it() {
    let got = read(3.5, true).expect("DT 3.5 with emedelay");
    assert!((got - 3.5).abs() < 0.2, "read {got}");
    assert_eq!(read(3.5, false), None);
    assert_eq!(
        read(0.0, true),
        None,
        "0 s is outside emedelay's +-1.5 s window"
    );
}

/// `my_fst4%decode` takes no `ncontest`: a Fox or contest setting leaves FST4's CQ pass as it is.
#[test]
fn contest_does_not_change_ap() {
    use mfsk_core::decoder::{ApMode, Contest};
    let tx = encoder::encode(Mode::Fst4S60, "CQ K1ABC FN42").unwrap();
    let sig = tx.synthesize(&encoder::TxAudio::new(12_000, 1000.0));
    let count = |ap: ApMode, contest: Contest| {
        (0..24)
            .filter(|&seed| {
                let mut slot = vec![0.0f32; 60 * 12_000];
                slot[12_000..12_000 + sig.len()].copy_from_slice(&sig);
                AwgnChannel::new(30.0, seed).apply(&mut slot);
                let pcm: Vec<i16> = slot
                    .iter()
                    .map(|v| (v * 100.0).clamp(-32000.0, 32000.0) as i16)
                    .collect();
                let mut dec = Decoder::<Fst4s60>::with_defaults();
                dec.params_mut().ap = ap;
                dec.params_mut().contest = contest;
                dec.decode(&SlotInput::i16(&pcm).period(0))
                    .rows
                    .iter()
                    .any(|r| r.decoded.text.trim() == "CQ K1ABC FN42")
            })
            .count()
    };
    let off = count(ApMode::Off, Contest::None);
    let none = count(ApMode::Full, Contest::None);
    eprintln!("AP off {off}, on {none} of 24");
    assert!(
        none > off,
        "the level must be one where the CQ pass matters"
    );
    assert_eq!(count(ApMode::Full, Contest::Fox), none);
    assert_eq!(count(ApMode::Full, Contest::GridExchange), none);
}

/// FST4W runs the same `fst4_sync_search`, so `emedelay` moves its window too.
#[cfg(feature = "fst4w")]
#[test]
fn fst4w_reads_eme_delay() {
    use mfsk_core::fst4w::Fst4w120;
    let text = "K1ABC FN42 33";
    let tx = encoder::encode(Mode::Fst4W120, text).unwrap();
    let sig = tx.synthesize(&encoder::TxAudio::new(12_000, 1500.0));
    let mut slot = vec![0.0f32; 120 * 12_000];
    let start = (4.5 * 12_000.0) as usize; // DT +3.5 s
    for (s, v) in slot[start..].iter_mut().zip(&sig) {
        *s = *v;
    }
    AwgnChannel::new(3.0, 7).apply(&mut slot);
    let pcm: Vec<i16> = slot
        .iter()
        .map(|v| (v * 1000.0).clamp(-32000.0, 32000.0) as i16)
        .collect();
    for (eme, want) in [(false, false), (true, true)] {
        let mut dec = Decoder::<Fst4w120>::with_defaults();
        dec.params_mut().eme_delay = eme;
        let rows = dec.decode(&SlotInput::i16(&pcm).period(0)).rows;
        let got = rows.iter().any(|r| r.decoded.text.trim() == text);
        assert_eq!(got, want, "emedelay {eme}: {} rows", rows.len());
    }
}
