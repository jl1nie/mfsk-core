//! `ApHint` locks a `/P` call (Type 2) and a `<CALL>` hash (what a station sends when it replies
//! to a non-standard call), as `ft8var`'s AP does (WSJT-X v3.3.0-beta13,
//! `lib/ft8var/ft8apsetvar.f90`); `ft8b` locks neither. Tier A: the locked bits are the ones
//! `pack77` writes. Tier B-like: AP gains recall on such a signal, and on noise alone it
//! decodes nothing (the precision guard of the new locks). Measurement:
//! `docs/notes/APHINT_SLASH_HASH.md`.
#[allow(dead_code)]
mod common;
use common::channel::{AwgnChannel, signal_power};
use mfsk_core::__internal::msg::decode_request::DecodeRequest;
use mfsk_core::ft8::Ft8;
use mfsk_core::msg::{ApHint, wsjt77};

/// Every locked bit of `hint` is the bit of `pack77(c1, c2, rpt)` there, and these positions are locked.
fn locked_equal_pack77(hint: &ApHint, c1: &str, c2: &str, rpt: &str, must_lock: &[usize]) {
    let msg = wsjt77::pack77(c1, c2, rpt).expect("pack");
    let (mask, values) = hint.build_bits(174);
    for i in 0..77 {
        if mask[i] == 1 && !(58..74).contains(&i) {
            assert_eq!(values[i], msg[i], "bit {i} of {c1} {c2}");
        }
    }
    for &i in must_lock {
        assert_eq!(mask[i], 1, "bit {i} of {c1} {c2} is not locked");
    }
}

#[test]
fn slash_p_locks_type_2_and_the_flag() {
    let h = ApHint::new().with_call1("JA1ABC/P").with_call2("K1XYZ");
    let must: Vec<usize> = (0..58).chain(74..77).collect();
    locked_equal_pack77(&h, "JA1ABC/P", "K1XYZ", "FN42", &must);
    // the second call, and a CQ in front of it
    let h = ApHint::new().with_call1("CQ").with_call2("JA1ABC/P");
    locked_equal_pack77(&h, "CQ", "JA1ABC/P", "PM95", &must);
    // i3 = 2 is what makes it a /P message
    let (mask, values) = h.build_bits(174);
    assert_eq!((mask[74], mask[75], mask[76]), (1, 1, 1));
    assert_eq!((values[74], values[75], values[76]), (0, 1, 0));
}

#[test]
fn slash_r_is_type_1_with_the_flag() {
    let h = ApHint::new().with_call1("JA1ABC/R").with_call2("K1XYZ");
    let must: Vec<usize> = (0..58).chain(74..77).collect();
    locked_equal_pack77(&h, "JA1ABC/R", "K1XYZ", "FN42", &must);
    let (_, values) = h.build_bits(174);
    assert_eq!((values[74], values[75], values[76]), (0, 0, 1));
}

#[test]
fn a_hash_locks_the_call_own_hash() {
    let h = ApHint::new().with_call1("<JA1ABC/1>").with_call2("K1XYZ");
    let must: Vec<usize> = (0..58).chain(74..77).collect();
    locked_equal_pack77(&h, "<JA1ABC/1>", "K1XYZ", "FN42", &must);
}

#[test]
fn a_call_with_no_28_bit_form_locks_nothing_and_not_the_type() {
    for call in ["JA1ABC/1", "PJ4/K1ABC", "<...>", "<>"] {
        let (mask, _) = ApHint::new().with_call1(call).build_bits(174);
        assert!(mask.iter().all(|&m| m == 0), "{call} locked something");
    }
    // the other call still locks, with the type
    let (mask, _) = ApHint::new()
        .with_call1("JA1ABC/1")
        .with_call2("K1XYZ")
        .build_bits(174);
    assert_eq!(mask[..29].iter().sum::<u8>(), 0);
    assert_eq!(mask[29..58].iter().sum::<u8>(), 29);
    assert_eq!(mask[74..77].iter().sum::<u8>(), 3);
}

#[test]
fn two_calls_no_message_carries_lock_neither() {
    // a hash beside a /P call, /R beside /P, CQ then a hash: `packjt77_grammar.f90:905-918`
    for (a, b) in [
        ("<JA1ABC/1>", "K1XYZ/P"),
        ("JA1ABC/R", "K1XYZ/P"),
        ("CQ", "<JA1ABC/1>"),
    ] {
        let (mask, _) = ApHint::new().with_call1(a).with_call2(b).build_bits(174);
        assert!(mask.iter().all(|&m| m == 0), "{a} {b} locked something");
    }
    // and the pairs that are messages are locked
    for (a, b) in [
        ("<JA1ABC/1>", "K1XYZ"),
        ("JA1ABC/R", "K1XYZ/R"),
        ("CQ", "K1XYZ/P"),
    ] {
        let (mask, _) = ApHint::new().with_call1(a).with_call2(b).build_bits(174);
        assert!(mask.contains(&1), "{a} {b} locked nothing");
    }
}

const N: usize = 16;
const SNR_DB: f32 = -22.0;

fn slot(msg77: Option<&[u8; 77]>, seed: u64) -> Vec<i16> {
    let mut a = vec![0f32; 180_000];
    let off = 6_000usize;
    let psig = if let Some(m) = msg77 {
        let itone = mfsk_core::engine::tx::message_to_tones::<Ft8>(m);
        let pcm = mfsk_core::engine::tx::synthesize_i16::<Ft8>(&itone, 12_000, 1500.0, 300);
        let len = pcm.len().min(a.len() - off);
        for i in 0..len {
            a[off + i] = pcm[i] as f32;
        }
        signal_power(&a[off..off + len])
    } else {
        45_000.0 // a signal of the same level, absent
    };
    let sigma = (psig * 6000.0 / 2500.0 / 10f32.powf(SNR_DB / 10.0)).sqrt();
    AwgnChannel::new(sigma, seed).apply(&mut a);
    a.iter()
        .map(|&x| x.clamp(-32767.0, 32767.0) as i16)
        .collect()
}

/// (decodes of `msg`, every other decode) over `N` slots; `msg` None: noise only.
fn run(msg: Option<&[u8; 77]>, hint: Option<&ApHint>) -> (usize, usize) {
    use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
    let (hits, others) = (AtomicUsize::new(0), AtomicUsize::new(0));
    std::thread::scope(|s| {
        for t in 0..4 {
            let (hits, others) = (&hits, &others);
            s.spawn(move || {
                for k in (t..N).step_by(4) {
                    let audio = slot(msg, 1000 + k as u64);
                    let mut req = DecodeRequest::<Ft8>::new(&audio, 300.0, 2700.0, 1.5, 15);
                    if let Some(h) = hint {
                        req = req.ap_hint(h).freq_hint(1500.0);
                    }
                    let mut hit = false;
                    for r in &req.decode().results {
                        if Some(r.message77()) == msg {
                            hit = true;
                        } else {
                            others.fetch_add(1, Relaxed);
                        }
                    }
                    hits.fetch_add(hit as usize, Relaxed);
                }
            });
        }
    });
    (hits.into_inner(), others.into_inner())
}

/// At -22 dB the AP of both calls is the gap between a decode and none; for a std call it was
/// already so, for a `/P` call and a hash it is since the locks above. Same slots, with and
/// without the hint.
#[test]
fn ap_gains_recall_on_slash_p_and_hash() {
    for (c1, c2, rpt, hint) in [
        (
            "JA1ABC/P",
            "K1XYZ",
            "FN42",
            ApHint::new().with_call1("JA1ABC/P").with_call2("K1XYZ"),
        ),
        (
            "<JA1ABC/1>",
            "K1XYZ",
            "FN42",
            ApHint::new().with_call1("<JA1ABC/1>").with_call2("K1XYZ"),
        ),
    ] {
        let msg = wsjt77::pack77(c1, c2, rpt).unwrap();
        let (without, ph0) = run(Some(&msg), None);
        let (with, ph1) = run(Some(&msg), Some(&hint));
        println!("{c1}: without AP {without}/{N}, with {with}/{N}, other decodes {ph0}/{ph1}");
        assert!(
            with >= without + N / 3,
            "{c1}: AP did not help ({without} -> {with} of {N})"
        );
        assert_eq!(ph1, 0, "{c1}: a decode that is not the transmitted message");
    }
}

/// Precision guard of the new locks: no signal, hints that lock a `/P` call and a hash,
/// nothing may come out.
#[test]
fn locked_slash_p_and_hash_decode_nothing_from_noise() {
    for hint in [
        ApHint::new().with_call1("JA1ABC/P").with_call2("K1XYZ"),
        ApHint::new().with_call1("CQ").with_call2("JA1ABC/P"),
        ApHint::new().with_call1("<JA1ABC/1>").with_call2("K1XYZ"),
    ] {
        let (_, others) = run(None, Some(&hint));
        assert_eq!(others, 0, "noise decoded with {hint:?}");
    }
}

/// The locks do not make a different message out of a real signal: a standard `JA1ABC K1XYZ FN42`
/// at -22 dB, hinted as the `/P` call, as a hash of the same call, and as another hash, comes out
/// as itself or not at all.
#[test]
fn a_hint_that_differs_in_the_suffix_or_the_hash_makes_no_other_message() {
    let msg = wsjt77::pack77("JA1ABC", "K1XYZ", "FN42").unwrap();
    for hint in [
        ApHint::new().with_call1("JA1ABC/P").with_call2("K1XYZ"),
        ApHint::new().with_call1("<JA1ABC>").with_call2("K1XYZ"),
        ApHint::new().with_call1("<JA1ABC/2>").with_call2("K1XYZ"),
        ApHint::new().with_call1("JA1ABC").with_call2("K1XYZ/P"),
    ] {
        let (_, others) = run(Some(&msg), Some(&hint));
        assert_eq!(
            others, 0,
            "{hint:?} made a decode that is not the transmitted message"
        );
    }
}

/// The QSO-context AP through the public decoder: a `/P` activator (`station`) hears the partner's
/// report at -22 dB, and nothing from noise alone.
#[test]
fn the_qso_context_ap_of_a_slash_p_mycall() {
    use mfsk_core::decoder::{ApMode, DecodeParams, Decoder, QsoProgress, SlotInput};
    let msg = wsjt77::pack77("JA1ABC/P", "K1XYZ", "FN42").unwrap();
    let rows = |msg: Option<&[u8; 77]>, ap: ApMode, seed: u64| {
        let params = DecodeParams::for_band((300.0, 2700.0))
            .rx_freq(1500.0)
            .station("JA1ABC/P", "PM95")
            .qso("K1XYZ", "", QsoProgress::Replying)
            .ap(ap);
        Decoder::<Ft8>::new(params)
            .decode(&SlotInput::i16(&slot(msg, seed)))
            .rows
    };
    let (mut without, mut with, mut noise) = (0, 0, 0);
    for k in 0..N as u64 {
        let hit = |ap| {
            rows(Some(&msg), ap, 1000 + k)
                .iter()
                .any(|r| r.decoded.text == "JA1ABC/P K1XYZ FN42")
        };
        without += hit(ApMode::Off) as usize;
        with += hit(ApMode::Full) as usize;
        noise += rows(None, ApMode::Full, 1000 + k).len();
    }
    println!("QSO context /P: without AP {without}/{N}, with {with}/{N}, noise rows {noise}");
    assert!(with >= without + N / 3, "{without} -> {with} of {N}");
    assert_eq!(noise, 0);
}
